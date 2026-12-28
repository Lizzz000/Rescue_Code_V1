#!/usr/bin/env python3
"""Rescue_omni ROS 2 Jazzy 生命周期管理器与纯 Python 状态协调器。"""
from __future__ import annotations

from dataclasses import dataclass
import os
import signal
import socket
import threading
import time
from typing import Callable

try:
    import rclpy
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from lifecycle_msgs.srv import ChangeState, GetState
    from omni_interfaces.msg import LifecycleSummary
    from omni_interfaces.srv import LifecycleControl
except ImportError:
    rclpy = None
    ReentrantCallbackGroup = MultiThreadedExecutor = SignalHandlerOptions = None
    Node = object
    DurabilityPolicy = QoSProfile = ReliabilityPolicy = None
    ChangeState = GetState = None
    LifecycleSummary = LifecycleControl = None


STATE_UNCONFIGURED = 1
STATE_INACTIVE = 2
STATE_ACTIVE = 3
STATE_FINALIZED = 4

TRANSITION_CONFIGURE = 1
TRANSITION_CLEANUP = 2
TRANSITION_ACTIVATE = 3
TRANSITION_DEACTIVATE = 4

STATE_LABELS = {
    0: 'unknown',
    STATE_UNCONFIGURED: 'unconfigured',
    STATE_INACTIVE: 'inactive',
    STATE_ACTIVE: 'active',
    STATE_FINALIZED: 'finalized',
}


@dataclass
class ManagedNodeStatus:
    name: str
    state_id: int = 0
    state_label: str = 'unknown'


class LifecycleCoordinator:
    """确定性生命周期状态转换规划器（纯 Python，可脱离 ROS 单测）。"""

    def __init__(self, managed_nodes: list[str] | tuple[str, ...]) -> None:
        self.managed_nodes = [str(n) for n in managed_nodes if str(n)]
        self.states: dict[str, int] = {name: STATE_UNCONFIGURED for name in self.managed_nodes}
        self.last_event: str = 'initialized'

    def set_state(self, node_name: str, state_id: int) -> None:
        if node_name in self.states:
            self.states[node_name] = int(state_id)

    def all_active(self) -> bool:
        return bool(self.managed_nodes) and all(
            self.states.get(n, 0) == STATE_ACTIVE for n in self.managed_nodes
        )

    def summary_rows(self) -> tuple[list[str], list[int], list[str]]:
        names = list(self.managed_nodes)
        ids = [self.states.get(n, 0) for n in names]
        labels = [STATE_LABELS.get(i, 'unknown') for i in ids]
        return names, ids, labels

    def _targets(self, target_node: str, reverse: bool = False) -> list[str]:
        if target_node:
            if target_node not in self.states:
                raise ValueError(f'unknown managed node: {target_node!r}')
            return [target_node]
        return list(reversed(self.managed_nodes)) if reverse else list(self.managed_nodes)

    def bring_up(
        self,
        transition_fn: Callable[[str, int], bool],
        get_state_fn: Callable[[str], int] | None = None,
        target_node: str = '',
    ) -> tuple[bool, str]:
        targets = self._targets(target_node)
        undo = []
        for name in targets:
            try:
                if get_state_fn is not None:
                    self.states[name] = get_state_fn(name)
                state = self.states[name]
                if state == STATE_ACTIVE:
                    continue
                if state == STATE_UNCONFIGURED:
                    if not transition_fn(name, TRANSITION_CONFIGURE):
                        raise RuntimeError(f'configure failed: {name}')
                    self.states[name] = STATE_INACTIVE
                    undo.append((name, TRANSITION_CLEANUP, STATE_UNCONFIGURED))
                elif state != STATE_INACTIVE:
                    raise RuntimeError(f'unreachable or invalid state: {name} ({state})')
                if not transition_fn(name, TRANSITION_ACTIVATE):
                    raise RuntimeError(f'activate failed: {name}')
                self.states[name] = STATE_ACTIVE
                undo.append((name, TRANSITION_DEACTIVATE, STATE_INACTIVE))
            except Exception as exc:
                errors = [str(exc)]
                for node, action, previous in reversed(undo):
                    if action == TRANSITION_CLEANUP and self.states[node] != STATE_INACTIVE:
                        continue
                    try:
                        if transition_fn(node, action):
                            self.states[node] = previous
                        else:
                            errors.append(f'rollback failed: {node} ({action})')
                    except Exception as rollback_error:
                        errors.append(f'rollback failed: {node}: {rollback_error}')
                self.last_event = '; '.join(errors)
                return False, self.last_event
        self.last_event = f'activated {target_node or "all"}'
        return True, self.last_event

    def bring_down(
        self,
        transition_fn: Callable[[str, int], bool],
        get_state_fn: Callable[[str], int] | None = None,
        target_node: str = '',
        cleanup: bool = True,
    ) -> tuple[bool, str]:
        failures = []
        for name in self._targets(target_node, reverse=True):
            try:
                if get_state_fn is not None:
                    self.states[name] = get_state_fn(name)
                cur = self.states[name]
                if cur == STATE_FINALIZED:
                    continue
                unknown = cur not in (STATE_ACTIVE, STATE_INACTIVE, STATE_UNCONFIGURED)
                if unknown:
                    failures.append(f'unreachable or invalid state: {name} ({cur})')
                    # 查询失败不代表变更服务也失效，仍尝试停机。
                    cur = STATE_ACTIVE
                if cur == STATE_ACTIVE:
                    if not transition_fn(name, TRANSITION_DEACTIVATE):
                        failures.append(f'deactivate failed: {name}')
                        if not unknown:
                            continue
                    else:
                        self.states[name] = STATE_INACTIVE
                    cur = STATE_INACTIVE
                if cleanup and cur == STATE_INACTIVE:
                    if not transition_fn(name, TRANSITION_CLEANUP):
                        failures.append(f'cleanup failed: {name}')
                        continue
                    self.states[name] = STATE_UNCONFIGURED
            except Exception as exc:
                # 单节点服务异常不能跳过后续节点，尤其是最后关停的底盘。
                failures.append(f'{name}: {exc}')
        if failures:
            self.last_event = '; '.join(failures)
            return False, self.last_event
        self.last_event = f'deactivated {target_node or "all"}'
        return True, self.last_event

    def reset(
        self,
        transition_fn: Callable[[str, int], bool],
        get_state_fn: Callable[[str], int] | None = None,
        target_node: str = '',
    ) -> tuple[bool, str]:
        ok, msg = self.bring_down(transition_fn, get_state_fn, target_node=target_node, cleanup=True)
        if not ok:
            return False, msg
        return self.bring_up(transition_fn, get_state_fn, target_node=target_node)


class LifecycleManagerNode(Node):
    """ROS 2 Jazzy Lifecycle Manager orchestrating managed C++ nodes."""

    def __init__(self) -> None:
        super().__init__('lifecycle_manager_node')
        managed = list(self.declare_parameter('managed_nodes', ['chassis_node']).value)
        self._autostart = bool(self.declare_parameter('autostart', True).value)
        self._timeout_s = float(self.declare_parameter('service_timeout_s', 5.0).value)
        self._configure_timeout_s = float(self.declare_parameter('configure_timeout_s', 30.0).value)
        self._stopping = threading.Event()
        self._lost_node = threading.Event()
        self.coordinator = LifecycleCoordinator(managed)
        self._lock = threading.Lock()
        self._cb_group = ReentrantCallbackGroup()
        self._executor: MultiThreadedExecutor | None = None

        self._change_clients = {
            name: self.create_client(
                ChangeState, f'/{name}/change_state', callback_group=self._cb_group)
            for name in self.coordinator.managed_nodes
        }
        self._get_clients = {
            name: self.create_client(
                GetState, f'/{name}/get_state', callback_group=self._cb_group)
            for name in self.coordinator.managed_nodes
        }

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_pub = self.create_publisher(
            LifecycleSummary, '/system/lifecycle_status', status_qos)
        self._ctrl_srv = self.create_service(
            LifecycleControl, '/system/lifecycle_command', self._on_control,
            callback_group=self._cb_group)
        self._boot_done = False
        self._boot_timer = self.create_timer(
            0.25, self._on_boot_tick, callback_group=self._cb_group)
        self._poll_timer = self.create_timer(
            1.0, self._on_poll_tick, callback_group=self._cb_group)

    def attach_executor(self, executor: MultiThreadedExecutor) -> None:
        self._executor = executor

    def _wait_service_interruptible(self, client, timeout_s: float, pump: bool = False) -> bool:
        deadline = time.monotonic() + timeout_s
        while pump or not self._stopping.is_set():
            if client.service_is_ready():
                return True
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            delay = min(0.1, remaining)
            if pump:
                time.sleep(delay)
            else:
                self._stopping.wait(delay)
        return False

    def _await_future(self, client, future, timeout_s: float, pump: bool):
        # 关停线程仍需要驱动执行器来完成最后的停机服务。
        deadline = time.monotonic() + timeout_s
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        try:
            while not future.done() and (pump or not self._stopping.is_set()):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                if pump and self._executor is not None:
                    self._executor.spin_once(timeout_sec=min(0.05, remaining))
                else:
                    done.wait(min(0.1, remaining))
            if future.done():
                return future.result()
        except Exception as exc:
            self.get_logger().error(f'Lifecycle service failed: {exc}')
        finally:
            if not future.done():
                client.remove_pending_request(future)
        return None

    def _call_change_state(self, node_name: str, transition_id: int, pump: bool = False) -> bool:
        client = self._change_clients[node_name]
        timeout_s = min(1.5, self._timeout_s) if pump else self._timeout_s
        discovery_s = min(0.2, timeout_s) if pump else timeout_s
        if not self._wait_service_interruptible(client, discovery_s, pump):
            if pump:
                # 服务已消失，跳过同一节点的 CLEANUP，继续关停其余节点。
                raise RuntimeError(f'Lifecycle service /{node_name}/change_state unavailable')
            self.get_logger().error(f'Lifecycle service /{node_name}/change_state unavailable')
            return False
        req = ChangeState.Request()
        req.transition.id = int(transition_id)
        future = client.call_async(req)
        if transition_id == TRANSITION_CONFIGURE:
            timeout_s = self._configure_timeout_s
        res = self._await_future(client, future, timeout_s, pump)
        if res is None:
            self.get_logger().error(f'Lifecycle /{node_name}/change_state failed or timed out')
            return False
        return bool(res and res.success)

    def _call_get_state(self, node_name: str, pump: bool = False,
                        timeout_limit_s: float | None = None) -> int:
        client = self._get_clients[node_name]
        timeout_s = min(1.0, self._timeout_s) if pump else self._timeout_s
        if timeout_limit_s is not None:
            timeout_s = min(timeout_s, timeout_limit_s)
        deadline = time.monotonic() + timeout_s
        discovery_s = min(0.2, timeout_s) if pump else timeout_s
        if not self._wait_service_interruptible(client, discovery_s, pump):
            return 0
        if timeout_limit_s is not None:
            timeout_s = max(0.0, deadline - time.monotonic())
        future = client.call_async(GetState.Request())
        res = self._await_future(client, future, timeout_s, pump)
        return int(res.current_state.id) if res else 0

    def _publish_summary(self) -> None:
        if self._stopping.is_set() or not rclpy.ok():
            return
        names, ids, labels = self.coordinator.summary_rows()
        msg = LifecycleSummary()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.node_names = names
        msg.state_ids = ids
        msg.state_labels = labels
        msg.all_active = self.coordinator.all_active()
        msg.last_event = self.coordinator.last_event
        self._status_pub.publish(msg)

    def _on_boot_tick(self) -> None:
        if self._boot_done or not self._lock.acquire(blocking=False):
            return
        try:
            self._boot_done = True
            self._boot_timer.cancel()
            if self._autostart and not self._stopping.is_set():
                ok, msg = self.coordinator.bring_up(
                    self._call_change_state, self._call_get_state)
                if ok:
                    self.get_logger().info(f'Lifecycle autostart complete: {msg}')
                elif not self._stopping.is_set():
                    self.get_logger().error(f'Lifecycle autostart failed: {msg}')
            self._publish_summary()
        finally:
            self._lock.release()

    def _on_poll_tick(self) -> None:
        if not self._lock.acquire(blocking=False):
            return
        try:
            for name in self.coordinator.managed_nodes:
                if self._stopping.is_set():
                    return
                was_active = self.coordinator.states[name] == STATE_ACTIVE
                try:
                    self.coordinator.set_state(name, self._call_get_state(name, timeout_limit_s=0.5))
                except Exception as exc:
                    self.coordinator.set_state(name, 0)
                    self.get_logger().error(f'Lifecycle /{name}/get_state failed: {exc}')
                # 组件被卸载时容器进程仍在，launch 无法收到该组件的退出事件。
                if was_active and self.coordinator.states[name] in (0, STATE_FINALIZED):
                    if not self._stopping.is_set():
                        self.get_logger().error(f'Active lifecycle node lost: {name}')
                        self._lost_node.set()
                    return
            self._publish_summary()
        finally:
            self._lock.release()

    def _on_control(self, req, res):
        target = str(req.target_node).strip()
        # 并发请求不能占满执行器，生命周期服务应答和启动器心跳也依赖它。
        if not self._lock.acquire(blocking=False):
            res.accepted = False
            res.message = 'lifecycle busy, check status before retrying'
            return res
        try:
            try:
                if self._stopping.is_set():
                    ok, msg = False, 'shutdown in progress'
                elif req.command == LifecycleControl.Request.CMD_ACTIVATE:
                    ok, msg = self.coordinator.bring_up(
                        self._call_change_state, self._call_get_state, target_node=target)
                elif req.command == LifecycleControl.Request.CMD_DEACTIVATE:
                    ok, msg = self.coordinator.bring_down(
                        self._call_change_state, self._call_get_state,
                        target_node=target, cleanup=False)
                    # 启动定时器前收到的有效停用命令不得随后被自动激活覆盖。
                    if ok and not self._boot_done:
                        self._boot_done = True
                        self._boot_timer.cancel()
                elif req.command == LifecycleControl.Request.CMD_RESET:
                    ok, msg = self.coordinator.reset(
                        self._call_change_state, self._call_get_state, target_node=target)
                else:
                    ok, msg = False, f'invalid lifecycle command: {req.command}'
            except Exception as exc:
                ok, msg = False, str(exc)
            res.accepted = bool(ok)
            res.message = str(msg)
            self._publish_summary()
        finally:
            self._lock.release()
        return res

    def shutdown_managed(self) -> None:
        self._stopping.set()
        with self._lock:
            ok, msg = self.coordinator.bring_down(
                lambda n, t: self._call_change_state(n, t, pump=True),
                lambda n: self._call_get_state(n, pump=True),
                cleanup=True,
            )
            if not ok:
                self.get_logger().error(f'Lifecycle shutdown incomplete: {msg}')
            self._publish_summary()


def main(args=None) -> None:
    # 导入期间收到的 Ctrl+C 在创建 DDS 线程前处理，避免初始化后再抢占服务。
    if hasattr(signal, 'sigpending') and signal.SIGINT in signal.sigpending():
        return
    if SignalHandlerOptions is not None:
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    else:
        rclpy.init(args=args)
    node = LifecycleManagerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    node.attach_executor(executor)
    stopping = False

    def _request_stop(_signum, _frame) -> None:
        nonlocal stopping
        stopping = True

    prev_sigint = signal.signal(signal.SIGINT, _request_stop)
    prev_sigterm = signal.signal(signal.SIGTERM, _request_stop)
    address = os.environ.get('OMNI_MANAGER_HEARTBEAT')
    heartbeat = None
    try:
        if address:
            heartbeat = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            heartbeat.setblocking(False)

            def send_heartbeat():
                nonlocal stopping
                try:
                    heartbeat.sendto(b'1', '\0' + address)
                except BlockingIOError:
                    return  # 已有心跳等待启动器读取。
                except ConnectionRefusedError:
                    stopping = True

            node.create_timer(0.1, send_heartbeat)
        while rclpy.ok() and not stopping and not node._lost_node.is_set():
            # launch 屏蔽的 SIGINT 留在待处理集合中，重复信号不能打断清理。
            if hasattr(signal, 'sigpending') and signal.SIGINT in signal.sigpending():
                break
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                node.shutdown_managed()
        finally:
            executor.shutdown()
            if heartbeat is not None:
                heartbeat.close()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            signal.signal(signal.SIGINT, prev_sigint)
            signal.signal(signal.SIGTERM, prev_sigterm)


if __name__ == '__main__':
    main()
