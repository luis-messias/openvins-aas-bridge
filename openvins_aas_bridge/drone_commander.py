#!/usr/bin/env python3
"""Drone action commander - executes a sequence of actions from a config file."""

import sys
import time
from pathlib import Path
from typing import Any, Dict, Optional, Tuple, Type

import rclpy
import yaml
from autopilot_interface_msgs.action import Land, Offboard, Orbit, Takeoff
from autopilot_interface_msgs.srv import SetReposition, SetSpeed
from rclpy.action import ActionClient
from rclpy.node import Node
from rosidl_runtime_py import set_message_fields


class DroneCommander(Node):
    """Orchestrates a sequence of drone actions from a YAML config file."""

    ACTION_TYPES: Dict[str, Tuple[Type, str]] = {
        'takeoff': (Takeoff, 'takeoff_action'),
        'offboard': (Offboard, 'offboard_action'),
        'orbit': (Orbit, 'orbit_action'),
        'land': (Land, 'land_action'),
    }

    def __init__(self, config_file: str = None):
        super().__init__('drone_commander')
        
        # Get config file path - try parameter first, then default
        self.config_file = config_file
        if not config_file:
            # Try to get from ROS parameters
            self.declare_parameter('config_file', '')
            param_value = self.get_parameter('config_file').value
            if param_value:
                self.config_file = param_value
            else:
                # Use default
                self.config_file = str(
                    Path(__file__).parent.parent / 'config' / 'drone_commander_exp0.yaml'
                )
        
        self.get_logger().info(f'Using config: {self.config_file}')
        self.config: Dict[str, Any] = {}
        # rename to avoid clobbering Node internals (Node may use _clients)
        self._action_clients: Dict[str, ActionClient] = {}
        self._service_clients: Dict[str, Any] = {}
        self._drone_id = self._resolve_drone_id()
        self._load_config()
    
    def _load_config(self) -> None:
        """Load action sequence from YAML config file."""
        try:
            with open(self.config_file, 'r') as f:
                self.config = yaml.safe_load(f)
            steps = self._get_steps()
            self.get_logger().info(f'Loaded config with {len(steps)} steps')
            for i, step in enumerate(steps, 1):
                self.get_logger().info(f'  [{i}] {step.get("action")}')
        except FileNotFoundError:
            self.get_logger().error(f'Config file not found: {self.config_file}')
            raise
        except yaml.YAMLError as e:
            self.get_logger().error(f'Failed to parse YAML: {e}')
            raise
    
    def _resolve_drone_id(self) -> str:
        """Resolve drone ID from parameter or config."""
        self.declare_parameter('drone_id', '1')
        param_value = self.get_parameter('drone_id').value
        if isinstance(param_value, (int, float)):
            return str(int(param_value))
        if isinstance(param_value, str) and param_value:
            return param_value
        config_value = None
        if isinstance(self.config, dict):
            config_value = self.config.get('drone_id')
        return str(config_value) if config_value else '1'

    def _action_key(self, action_name: str) -> Optional[str]:
        lower_name = action_name.lower()
        for key in self.ACTION_TYPES:
            if lower_name.endswith(f'/{key}_action') or lower_name.endswith(f'{key}_action'):
                return key
        return None

    def _normalize_action_name(self, action_name: str) -> str:
        if action_name.startswith('/'):
            return action_name
        if action_name in self.ACTION_TYPES:
            return f'/Drone{self._drone_id}/{action_name}_action'
        return action_name

    def _get_client(self, action_name: str) -> Tuple[ActionClient, Type]:
        action_name = self._normalize_action_name(action_name)
        key = self._action_key(action_name)
        if key is None:
            raise ValueError(f'Unsupported action endpoint: {action_name}')

        action_type, _ = self.ACTION_TYPES[key]
        if action_name not in self._action_clients:
            self._action_clients[action_name] = ActionClient(self, action_type, action_name)
        return self._action_clients[action_name], action_type

    def _get_service_client(self, service_key: str):
        if service_key not in self._service_clients:
            if service_key == 'reposition':
                service_name = f'/Drone{self._drone_id}/set_reposition'
                self._service_clients[service_key] = self.create_client(SetReposition, service_name)
            elif service_key == 'speed':
                service_name = f'/Drone{self._drone_id}/set_speed'
                self._service_clients[service_key] = self.create_client(SetSpeed, service_name)
            else:
                raise ValueError(f'Unsupported service key: {service_key}')
        return self._service_clients[service_key]

    def _build_goal(self, action_name: str, goal_params: Dict[str, Any]):
        _, action_type = self._get_client(action_name)
        goal_msg = action_type.Goal()
        # Map common, user-friendly keys to the actual goal field names
        # for the autopilot_interface_msgs actions.
        ALIASES = {
            'takeoff': {
                'altitude': 'takeoff_altitude',
            },
            'land': {
                'altitude': 'landing_altitude',
            },
            'offboard': {
                'duration': 'max_duration_sec',
                'setpoint_type': 'offboard_setpoint_type',
            },
            'orbit': {
                'radius': 'radius',
                'altitude': 'altitude',
                # keep 'speed' and 'duration' as extras (many orbit goals don't have them)
            },
        }

        if goal_params:
            # determine action key to find aliases
            key = self._action_key(action_name)
            allowed = set()
            try:
                allowed = set(goal_msg.get_fields_and_field_types().keys())
            except Exception:
                pass

            mapped: Dict[str, Any] = {}
            for k, v in (goal_params or {}).items():
                target = None
                if k in allowed:
                    target = k
                elif key in ALIASES and k in ALIASES[key]:
                    cand = ALIASES[key][k]
                    if cand in allowed:
                        target = cand
                if target is not None:
                    mapped[target] = v
                else:
                    self.get_logger().warn(f"Ignoring unknown goal field '{k}' for action {action_name}")

            if mapped:
                set_message_fields(goal_msg, mapped)
        return goal_msg

    def _get_steps(self) -> list:
        if isinstance(self.config, dict):
            steps = self.config.get('steps')
            if isinstance(steps, list):
                return steps
            actions = self.config.get('actions')
            if isinstance(actions, list):
                # backward compatible with old format
                converted = []
                for action in actions:
                    converted.append({
                        'action': action.get('action'),
                        'params': action.get('goal', {}),
                        'timeout': action.get('timeout', 30.0),
                    })
                return converted
        return []

    def _send_action_goal(self, action_name: str, goal_params: Dict[str, Any], timeout: float) -> bool:
        """Send a goal and block until result (synchronous)."""
        action_name = self._normalize_action_name(action_name)
        client, _ = self._get_client(action_name)
        goal_msg = self._build_goal(action_name, goal_params)

        self.get_logger().info(f'Waiting for action server: {action_name}')
        if not client.wait_for_server(timeout_sec=timeout):
            self.get_logger().error(f'Action server not available: {action_name}')
            return False

        # Avoid feedback callback to reduce callback-path crashes in some rmw setups.
        send_goal_future = client.send_goal_async(goal_msg)
        # block until send_goal completes
        rclpy.spin_until_future_complete(self, send_goal_future)
        if not send_goal_future.done():
            self.get_logger().error(f'Send goal future did not complete for {action_name}')
            return False
        goal_handle = send_goal_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f'Goal rejected: {action_name}')
            return False

        self.get_logger().info(f'Goal accepted: {action_name}; waiting for result')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        if not result_future.done():
            self.get_logger().error(f'Result future did not complete for {action_name}')
            return False
        result = result_future.result()

        status = getattr(result, 'status', None)
        result_msg = getattr(result, 'result', None)
        if result_msg is not None and hasattr(result_msg, 'success'):
            success = bool(result_msg.success)
        else:
            success = status == 4 if status is not None else True

        if not success:
            self.get_logger().error(f'Action failed: {action_name} (status={status})')
            return False

        self.get_logger().info(f'Action completed: {action_name} (status={status})')
        return True

    def _call_service(self, service_key: str, params: Dict[str, Any], timeout: float) -> bool:
        client = self._get_service_client(service_key)
        if not client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error(f'Service not available: {service_key}')
            return False

        req = client.srv_type.Request()
        if params:
            set_message_fields(req, params)

        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if not future.done():
            self.get_logger().error(f'Service call did not complete: {service_key}')
            return False
        resp = future.result()
        success = getattr(resp, 'success', True)
        if not success:
            msg = getattr(resp, 'message', '')
            self.get_logger().error(f'Service failed: {service_key} {msg}'.strip())
        return bool(success)

    def _wait_step(self, duration: float) -> None:
        end_time = time.monotonic() + max(0.0, duration)
        while time.monotonic() < end_time:
            rclpy.spin_once(self, timeout_sec=0.1)

    def run_sequence(self) -> bool:
        """Execute the configured action sequence."""
        steps = self._get_steps()
        
        if not steps:
            self.get_logger().error('No actions defined in config')
            return False
        
        self.get_logger().info(f'Starting sequence with {len(steps)} steps')
        
        for i, step in enumerate(steps, 1):
            action_name = step.get('action')
            params = step.get('params', {}) or {}
            timeout = step.get('timeout', 30.0)
            
            self.get_logger().info(
                f'[{i}/{len(steps)}] Running step: {action_name}'
            )
            if params:
                self.get_logger().info(f'  Params: {params}')
            
            try:
                if action_name == 'wait':
                    self._wait_step(float(params.get('duration', 0.0)))
                    success = True
                elif action_name in self.ACTION_TYPES or (isinstance(action_name, str) and action_name.endswith('_action')):
                    success = self._send_action_goal(action_name, params, timeout)
                elif action_name == 'reposition':
                    success = self._call_service('reposition', params, timeout)
                elif action_name == 'speed':
                    success = self._call_service('speed', params, timeout)
                else:
                    self.get_logger().error(f'Unsupported step action: {action_name}')
                    return False
                
                if success:
                    self.get_logger().info(f'[{i}/{len(steps)}] ✓ Step succeeded')
                else:
                    self.get_logger().error(f'[{i}/{len(steps)}] ✗ Step failed or timed out')
                    return False
                    
            except Exception as e:
                self.get_logger().error(f'[{i}/{len(steps)}] ✗ Error: {e}')
                import traceback
                traceback.print_exc()
                return False
        
        self.get_logger().info('✓ Sequence completed successfully')
        return True


def main(argv=None):
    """Main entry point (synchronous)."""
    rclpy.init(args=argv)

    config_file = None
    if argv and len(argv) > 0:
        config_file = argv[0]

    node = None
    try:
        node = DroneCommander(config_file=config_file)
        # run sequence synchronously
        success = node.run_sequence()
        return 0 if success else 1

    except Exception as e:
        print(f'Fatal error: {e}', file=sys.stderr)
        import traceback
        traceback.print_exc()
        return 1

    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        rclpy.shutdown()


def entry_point(args=None):
    """Entry point for ros2 run."""
    sys.exit(main(args))


if __name__ == '__main__':
    entry_point(sys.argv[1:])