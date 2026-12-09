import threading
import time
from typing import Dict, List, Optional

from controller_manager_msgs.msg import ControllerManagerActivity
from lifecycle_msgs.msg import TransitionEvent
from lifecycle_msgs.srv import GetState
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.event_handler import QoSSubscriptionMatchedInfo, SubscriptionEventCallbacks
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future

from foreman.engine import ForemanEngine
from foreman.types import Component, ComponentType, ForemanErrorCategory, LifecycleState

# Period of the timer that sends get_state/ again while the initial state is missing.
GET_STATE_RETRY_PERIOD_S = 0.5
# A get_state/ request without response after this time is dropped and sent again.
GET_STATE_TIMEOUT_S = 2.0


class ComponentStateMonitor:
    """
    Observes full system state from all sources, merges the component state and pushes it to the Engine.

    Sources:
      - /<controller_manager>/activity (TRANSIENT_LOCAL): HW + Controllers
      - /<node>/transition_event (VOLATILE, with matched event): Lifecycle Nodes

    Lifecycle node discovery and death detection uses the QpS "matched event" on the
    transition_event topic. When the publisher appears (node started), we call
    get_state/ service for initial state. The publisher can match before the service is
    discovered, so the call is sent again until a response arrives or a transition event gives
    the state. When the publisher disappears (node died), we mark FINALIZED.
    https://docs.ros.org/en/rolling/Concepts/Intermediate/About-Quality-of-Service-Settings.html#matched-events
    """

    def __init__(
        self,
        node: Node,
        engine: ForemanEngine,
        controller_manager_name: str,
        lifecycle_nodes: List[str],
    ):
        self._node = node
        self._engine = engine
        self._logger_prefix = "Adapters.ComponentStateMonitor:"

        self._cm_components: Dict[str, Component] = {}
        self._lc_components: Dict[str, Component] = {}
        self._lc_nodes_alive: Dict[str, bool] = {n: False for n in lifecycle_nodes}

        # --- Controller Manager /activity topic ---
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._subscription = self._node.create_subscription(
            ControllerManagerActivity,
            f"/{controller_manager_name}/activity",
            self._activity_callback,
            qos_profile,
            callback_group=self._node.callback_group_subscriber,
        )
        self._node.get_logger().info(
            f"{self._logger_prefix} Subscribed to /{controller_manager_name}/activity"
        )

        # --- Lifecycle node monitoring ---
        self._lc_node_get_state_clients: Dict[str, object] = {}
        # Initial state is missing for these nodes.
        self._lc_get_state_pending: Dict[str, bool] = {n: False for n in lifecycle_nodes}
        self._lc_get_state_futures: Dict[str, Optional[Future]] = {
            n: None for n in lifecycle_nodes
        }
        self._lc_get_state_sent_at: Dict[str, float] = {n: 0.0 for n in lifecycle_nodes}
        self._lc_get_state_lock = threading.Lock()

        for lc_node_name in lifecycle_nodes:
            self._lc_node_get_state_clients[lc_node_name] = self._node.create_client(
                GetState,
                f"/{lc_node_name}/get_state",
                callback_group=self._node.callback_group_services,
            )

            # this matched event on transition_event/ topic handles both
            # discovery (publisher appeared) and death detection (publisher disappeared).
            # https://docs.ros.org/en/jazzy/p/rclpy/rclpy.event_handler.html#rclpy.event_handler.SubscriptionEventCallbacks
            # also, we're in a loop, so we need to pass lc_node_name explicitly to the lambda as well.
            event_callbacks = SubscriptionEventCallbacks(
                matched=lambda info, n=lc_node_name: self._on_lifecycle_publisher_matched(n, info)
            )
            self._node.create_subscription(
                TransitionEvent,
                f"/{lc_node_name}/transition_event",
                callback=lambda msg, n=lc_node_name: self._lifecycle_transition_event_callback(
                    n, msg
                ),
                qos_profile=10,
                event_callbacks=event_callbacks,
                callback_group=self._node.callback_group_subscriber,
            )

        if lifecycle_nodes:
            self._get_state_retry_timer = self._node.create_timer(
                GET_STATE_RETRY_PERIOD_S,
                self._retry_get_state_callback,
                callback_group=MutuallyExclusiveCallbackGroup(),
            )
            self._node.get_logger().info(
                f"{self._logger_prefix} Monitoring lifecycle nodes: {lifecycle_nodes}"
            )

    # TODO: use matched event for this topic as well? That way we know if controller manager dies.
    # Minor. Currently we catch unexpected transitions in the engine (all components go to finalized)
    def _activity_callback(self, msg: ControllerManagerActivity):
        """Parse /activity message into components and push merged state."""
        components = {}

        for hw_msg in msg.hardware_components:
            try:
                components[hw_msg.name] = Component(
                    name=hw_msg.name,
                    component_type=ComponentType.HARDWARE,
                    lifecycle_state=LifecycleState(hw_msg.state.id),
                )
            except ValueError:
                continue

        for ctrl_msg in msg.controllers:
            try:
                components[ctrl_msg.name] = Component(
                    name=ctrl_msg.name,
                    component_type=ComponentType.CONTROLLER,
                    lifecycle_state=LifecycleState(ctrl_msg.state.id),
                )
            except ValueError:
                continue

        self._cm_components = components
        self._push_merged_state()

    def _on_lifecycle_publisher_matched(self, name: str, info: QoSSubscriptionMatchedInfo):
        """DDS matched event: lifecycle node's transition_event publisher appeared or disappeared."""
        if info.current_count > 0 and not self._lc_nodes_alive[name]:
            # node appeared, get initial state
            self._lc_nodes_alive[name] = True
            with self._lc_get_state_lock:
                self._lc_get_state_pending[name] = True
            self._lifecycle_call_get_state(name)

        elif info.current_count == 0 and self._lc_nodes_alive[name]:
            # node disappeared, crashed
            self._lc_nodes_alive[name] = False
            self._lifecycle_drop_get_state(name)
            self._lc_components[name] = Component(
                name=name,
                component_type=ComponentType.LIFECYCLE_NODE,
                lifecycle_state=LifecycleState.FINALIZED,
            )
            self._node.get_logger().warning(
                f"{self._logger_prefix} Lifecycle node '{name}' disconnected."
            )
            self._push_merged_state()

    def _retry_get_state_callback(self):
        """Timer: send get_state/ again for nodes without initial state."""
        for name in self._lc_get_state_pending:
            self._lifecycle_call_get_state(name)

    def _lifecycle_call_get_state(self, name: str):
        """Send /<node>/get_state if the initial state is missing and no request is in flight."""
        client = self._lc_node_get_state_clients[name]
        with self._lc_get_state_lock:
            if not self._lc_get_state_pending[name]:
                return

            future = self._lc_get_state_futures[name]
            now = time.monotonic()
            if future is not None:
                if (
                    not future.done()
                    and now - self._lc_get_state_sent_at[name] < GET_STATE_TIMEOUT_S
                ):
                    return
                if not future.done():
                    self._node.get_logger().warning(
                        f"{self._logger_prefix} No get_state response from '{name}' "
                        f"after {GET_STATE_TIMEOUT_S} s. Sending again."
                    )
                    client.remove_pending_request(future)
                self._lc_get_state_futures[name] = None

            if not client.service_is_ready():
                return

            future = client.call_async(GetState.Request())
            self._lc_get_state_futures[name] = future
            self._lc_get_state_sent_at[name] = now

        # outside the lock: rclpy calls the callback directly if the future is already done
        # TODO: we can maybe use add_done_callback in node.py as well, for ease of use, now that we learned about it?
        future.add_done_callback(lambda f: self._on_lifecycle_get_state_response(name, f))

    def _lifecycle_drop_get_state(self, name: str):
        """Stop waiting for the initial state of a node."""
        with self._lc_get_state_lock:
            self._lc_get_state_pending[name] = False
            future = self._lc_get_state_futures[name]
            if future is not None and not future.done():
                self._lc_node_get_state_clients[name].remove_pending_request(future)
            self._lc_get_state_futures[name] = None

    def _on_lifecycle_get_state_response(self, name: str, future: Future):
        with self._lc_get_state_lock:
            if (
                future is not self._lc_get_state_futures[name]
                or not self._lc_get_state_pending[name]
            ):
                # outdated request: sent again, node disconnected, or state already known
                return
            self._lc_get_state_futures[name] = None
            try:
                response = future.result()
                state = LifecycleState(response.current_state.id)
            except Exception as e:
                # the retry timer sends the request again
                self._node.get_logger().warning(
                    f"{self._logger_prefix} Failed to get state for '{name}': {e}"
                )
                return
            self._lc_get_state_pending[name] = False

        self._lc_components[name] = Component(
            name=name, component_type=ComponentType.LIFECYCLE_NODE, lifecycle_state=state
        )
        self._node.get_logger().info(
            f"{self._logger_prefix} Lifecycle node '{name}' discovered. State: {state.name}"
        )
        self._push_merged_state()

    def _lifecycle_transition_event_callback(self, name: str, msg: TransitionEvent):
        """Reactive state update from /<node>/transition_event."""
        try:
            new_state = LifecycleState(msg.goal_state.id)
            # a transition event gives the current state, get_state/ is not needed anymore
            self._lifecycle_drop_get_state(name)
            self._lc_components[name] = Component(
                name=name, component_type=ComponentType.LIFECYCLE_NODE, lifecycle_state=new_state
            )
            self._push_merged_state()
        except ValueError:
            pass

    def _push_merged_state(self):
        """Combine all sources and push complete state to the engine."""
        all_components = list(self._cm_components.values()) + list(self._lc_components.values())

        was_ready = self._engine.is_ready
        response = self._engine.set_system_state(all_components)

        if not was_ready and self._engine.is_ready:
            self._node.get_logger().info(
                f"{self._logger_prefix} Foreman is READY. Fresh state received."
            )

        if not response.success and response.error:
            log = (
                self._node.get_logger().warning
                if response.error.category == ForemanErrorCategory.UNEXPECTED_STATE
                else self._node.get_logger().error
            )
            log(
                f"{self._logger_prefix} [{response.error.category.value}] \n{response.error.message}"
            )

        if response.missing_components:
            self._node.get_logger().warning(
                f"{self._logger_prefix} Configured components not observed "
                f"(check names in scenario.yaml against /activity and lifecycle nodes): "
                f"{response.missing_components}"
            )
