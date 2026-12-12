#!/usr/bin/env python3

import argparse
import json
import math
import yaml
import os
import queue
import re
import signal
import subprocess
import threading
import time
import shlex
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import rosgraph
import rospy
import tkinter as tk
from actionlib_msgs.msg import GoalID
from formation_msgs.msg import RobotFormationStatus, ShapeTask
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, UInt8, String
from tkinter import filedialog, messagebox, scrolledtext, ttk

try:
    from dynamic_reconfigure.client import Client as DynamicReconfigureClient
except Exception:
    DynamicReconfigureClient = None


PHASE_LABELS = {
    RobotFormationStatus.PHASE_IDLE: "Idle",
    RobotFormationStatus.PHASE_NAVIGATE: "Navigate",
    RobotFormationStatus.PHASE_STAGING: "Staging",
    RobotFormationStatus.PHASE_SHAPE_ACTIVE: "ShapeActive",
    RobotFormationStatus.PHASE_CONVERGED: "Converged",
    RobotFormationStatus.PHASE_ERROR: "Error",
}

SHAPE_CHOICES = [
    "rectangle",
    "ring",
    "triangle",
    "line",
    "sphere",
    "letter_o",
    "letter_r",
    "letter_b",
    "letter_y",
    "starfish",
    "snowflake",
]

GATHER_MISSION_CHOICES = [
    ("时间最短", "fastest"),
    ("总能耗最小", "energy"),
    ("带空间距离约束的最快聚集", "space"),
]
GATHER_MISSION_LABEL_TO_VALUE = {label: value for label, value in GATHER_MISSION_CHOICES}
GATHER_MISSION_VALUE_TO_LABEL = {value: label for label, value in GATHER_MISSION_CHOICES}

CONNECTION_TIMEOUT_SEC = 3.0
STALE_TIMEOUT_SEC = 10.0

SCRIPT_ARG_DEFS: List[Tuple[str, str, str]] = [
    ("start_roscore", "START_ROSCORE", "false"),
    ("launch_map_server", "LAUNCH_MAP_SERVER", "true"),
    ("auto_start_gather", "AUTO_START_GATHER", "false"),
    ("roscore_wait", "ROSCORE_WAIT", "8.0"),
    ("ros_master_uri", "ROS_MASTER_URI_VALUE", ""),
    ("ros_ip", "ROS_IP_VALUE", ""),
    ("map_file", "MAP_FILE_VALUE", ""),
    ("start_gather_delay", "START_GATHER_DELAY", "2.0"),
    ("start_gather_wait_started", "START_GATHER_WAIT_STARTED", "5.0"),
    ("start_gather_wait_connections", "START_GATHER_WAIT_CONNECTIONS", "2.0"),
    ("start_gather_repeat", "START_GATHER_REPEAT", "3"),
    ("start_gather_rate", "START_GATHER_RATE", "5.0"),
]

SCRIPT_ARG_KEYS = [item[0] for item in SCRIPT_ARG_DEFS]

HOST_ROS_NODES_TO_KILL = [
    "/group_gather_coordinator",
    "/group_map_server",
    "/fm2_gather_node",
    "/fm2_map_combine_node",
    "/c_plan_monitor",
    "/shape_task_supervisor",
    "/map_server_for_test",
]
HOST_LOCK_FILE = Path("/tmp/shape_assembly_real_robot.lock")
HOST_PROCESS_KILL_TIMEOUT_MS = 3000
SCRIPT_ARG_VAR_MAP = {item[1]: item[0] for item in SCRIPT_ARG_DEFS}
SCRIPT_ARG_DEFAULTS = {item[0]: item[2] for item in SCRIPT_ARG_DEFS}
COMMON_HOST_ARG_KEYS = ("agent_number", "robot_ids", "shape_type", "shape_scale", "mission")


def parse_robot_ids(text: str) -> List[int]:
    values = []
    for item in str(text).replace("[", "").replace("]", "").split(","):
        item = item.strip()
        if not item:
            continue
        value = int(item)
        if value <= 0:
            raise ValueError("robot id must be positive")
        values.append(value)
    if not values:
        raise ValueError("robot ids cannot be empty")
    return values


def robot_ids_arg(robot_ids: List[int]) -> str:
    return "robot_ids:=[{}]".format(",".join(str(v) for v in robot_ids))


def launch_arg_pair(arg: str) -> Tuple[str, str]:
    if ":=" not in arg:
        return arg, ""
    return arg.split(":=", 1)


def launch_args_to_dict(args: List[str]) -> Dict[str, str]:
    result: Dict[str, str] = {}
    for arg in args:
        key, value = launch_arg_pair(str(arg))
        if key:
            result[key] = value
    return result


def discover_launch_arg_defaults(launch_path: Path) -> Dict[str, str]:
    defaults: Dict[str, str] = {}
    if not launch_path.exists():
        return defaults
    try:
        root = ET.parse(str(launch_path)).getroot()
    except ET.ParseError:
        return defaults
    for node in root.findall(".//arg"):
        name = str(node.attrib.get("name", "")).strip()
        if not name or name in defaults:
            continue
        defaults[name] = str(node.attrib.get("default", ""))
    return defaults


def parse_host_defaults(config_path: Path) -> Dict[str, str]:
    defaults = {
        "agent_number": "4",
        "robot_ids": "1,2,3,4,5,6",
        "shape_type": "rectangle",
        "shape_scale": "1.0",
        "mission": "fastest",
    }
    if not config_path.exists():
        return defaults

    text = config_path.read_text(encoding="utf-8", errors="ignore")
    patterns = {
        "agent_number": r'"agent_number:=([^"]+)"',
        "robot_ids": r'"robot_ids:=\[([^\]]*)\]"',
        "shape_type": r'"shape_type:=([^"]+)"',
        "shape_scale": r'"shape_scale:=([^"]+)"',
        "mission": r'"mission:=([^"]+)"',
    }
    for key, pattern in patterns.items():
        match = re.search(pattern, text)
        if match:
            defaults[key] = match.group(1).strip()
    return defaults


def normalize_gather_mission(value: str) -> str:
    text = str(value or "").strip()
    if text in GATHER_MISSION_LABEL_TO_VALUE:
        return GATHER_MISSION_LABEL_TO_VALUE[text]
    if text in GATHER_MISSION_VALUE_TO_LABEL:
        return text
    return "fastest"


def gather_mission_label(value: str) -> str:
    mission = normalize_gather_mission(value)
    return GATHER_MISSION_VALUE_TO_LABEL.get(mission, GATHER_MISSION_VALUE_TO_LABEL["fastest"])


def _launch_arg_key(arg: str) -> str:
    if ":=" not in arg:
        return arg
    return arg.split(":=", 1)[0]


def merge_launch_args(base_args: List[str], override_args: List[str]) -> List[str]:
    merged = list(base_args)
    for candidate in override_args:
        key = _launch_arg_key(candidate)
        replaced = False
        for idx, existing in enumerate(merged):
            if _launch_arg_key(existing) == key:
                merged[idx] = candidate
                replaced = True
                break
        if not replaced:
            merged.append(candidate)
    return merged


def load_host_config_snapshot(config_path: Path, ws_root: Path) -> Dict[str, object]:
    snapshot: Dict[str, object] = dict(SCRIPT_ARG_DEFAULTS)
    snapshot["host_launch_args"] = []
    if not config_path.exists():
        return snapshot

    cfg_prints = []
    for env_name in SCRIPT_ARG_VAR_MAP:
        cfg_prints.append(f'printf \'__CFG__ {env_name}=%s\\n\' "${{{env_name}-}}"')
    cfg_print_block = "\n".join(cfg_prints)
    command = f"""
set -e
ROOT_DIR={shlex.quote(str(ws_root))}
source {shlex.quote(str(config_path))}
{cfg_print_block}
for arg in "${{HOST_LAUNCH_ARGS[@]}}"; do
  printf '__ARG__ %s\\n' "$arg"
done
"""
    proc = subprocess.run(
        ["bash", "-lc", command],
        cwd=str(ws_root),
        text=True,
        capture_output=True,
        check=True,
    )

    host_launch_args: List[str] = []
    for raw_line in proc.stdout.splitlines():
        line = raw_line.strip()
        if line.startswith("__CFG__ "):
            payload = line[len("__CFG__ ") :]
            if "=" in payload:
                key, value = payload.split("=", 1)
                if key in SCRIPT_ARG_VAR_MAP:
                    snapshot[SCRIPT_ARG_VAR_MAP[key]] = value
        elif line.startswith("__ARG__ "):
            host_launch_args.append(line[len("__ARG__ ") :])

    snapshot["host_launch_args"] = host_launch_args
    return snapshot


def _bash_single_quote(value: str) -> str:
    return "'" + str(value).replace("'", "'\"'\"'") + "'"


def write_host_config(config_path: Path, script_values: Dict[str, str], host_launch_args: List[str]) -> None:
    env_by_key = {key: env_name for key, env_name, _default in SCRIPT_ARG_DEFS}
    lines = [
        "# Host startup config for start_host.sh.",
        "# This file is sourced by bash. Keep it shell-compatible.",
        "",
    ]
    for key in SCRIPT_ARG_KEYS:
        env_name = env_by_key[key]
        value = str(script_values.get(key, SCRIPT_ARG_DEFAULTS.get(key, "")))
        lines.append(f"{env_name}={_bash_single_quote(value)}")
    lines.extend(
        [
            "",
            "# All entries are forwarded to turn_on_wheeltec_robot/shape_assembly_host.launch.",
            "HOST_LAUNCH_ARGS=(",
        ]
    )
    for arg in host_launch_args:
        lines.append(f"  {_bash_single_quote(arg)}")
    lines.extend([")", ""])
    config_path.write_text("\n".join(lines), encoding="utf-8")


class RosInterface:
    def __init__(self, app: "HostControlUI") -> None:
        self.app = app
        self.node_ready = False
        self.gather_pub = None
        self.group_pub = None
        self.current_ids: List[int] = []
        self.current_namespace_prefix = ""
        self.robot_odom_subs = {}
        self.robot_status_subs = {}
        self.robot_move_base_cancel_pubs = {}
        self.group_pub = rospy.Publisher("/group_gather/start", UInt8, queue_size=1)
        self.global_subs = [
            rospy.Subscriber("/group_gather_coordinator/state", String, self._group_cb, queue_size=1),]

    def ensure_node(self) -> bool:
        if self.node_ready:
            return True
        if not rosgraph.is_master_online():
            return False

        rospy.init_node("host_control_ui", anonymous=True, disable_signals=True)
        self.gather_pub = rospy.Publisher("/gather_signal", UInt8, queue_size=1)
        self.global_subs = [
            rospy.Subscriber("/shape_assembly/task", ShapeTask, self._task_cb, queue_size=2),
            rospy.Subscriber("/gather_started", UInt8, self._gather_started_cb, queue_size=2),
            rospy.Subscriber("/gather_signal", UInt8, self._gather_signal_cb, queue_size=10),
            rospy.Subscriber("/fm2_gather/preview_center", PoseStamped, self._preview_center_cb, queue_size=2),
            rospy.Subscriber("/fm2_gather/estimated_gather_cost", Float64, self._estimated_gather_cost_cb, queue_size=2),
        ]
        self.node_ready = True
        self.reconfigure_robot_subs(self.app.get_configured_robot_ids())
        return True

    def _group_cb(self, msg) -> None:
        # Tk widgets are updated only by the UI tick thread.
        try:
            self.app.group_state_queue.put(json.loads(msg.data))
        except (ValueError, TypeError):
            pass

    def reconfigure_robot_subs(self, robot_ids: List[int]) -> None:
        if not self.node_ready:
            return
        namespace_prefix = self.app.get_robot_namespace_prefix()
        if namespace_prefix != self.current_namespace_prefix:
            for sub in self.robot_odom_subs.values():
                sub.unregister()
            for sub in self.robot_status_subs.values():
                sub.unregister()
            for pub in self.robot_move_base_cancel_pubs.values():
                pub.unregister()
            self.robot_odom_subs.clear()
            self.robot_status_subs.clear()
            self.robot_move_base_cancel_pubs.clear()
            self.current_ids = []
            self.current_namespace_prefix = namespace_prefix
            self.app.robot_states.clear()
        target_ids = sorted(set(robot_ids))
        current_ids = set(self.current_ids)
        target_set = set(target_ids)

        for rid in sorted(current_ids - target_set):
            sub = self.robot_odom_subs.pop(rid, None)
            if sub is not None:
                sub.unregister()
            sub = self.robot_status_subs.pop(rid, None)
            if sub is not None:
                sub.unregister()
            pub = self.robot_move_base_cancel_pubs.pop(rid, None)
            if pub is not None:
                pub.unregister()

        for rid in sorted(target_set - current_ids):
            robot_namespace = self.robot_namespace(rid)
            self.robot_odom_subs[rid] = rospy.Subscriber(
                f"{robot_namespace}/odom",
                Odometry,
                self._odom_cb,
                callback_args=rid,
                queue_size=20,
            )
            self.robot_status_subs[rid] = rospy.Subscriber(
                f"{robot_namespace}/shape_assembly/status",
                RobotFormationStatus,
                self._robot_status_cb,
                callback_args=rid,
                queue_size=20,
            )
            self.robot_move_base_cancel_pubs[rid] = rospy.Publisher(
                f"{robot_namespace}/move_base/cancel",
                GoalID,
                queue_size=1,
            )

        self.current_ids = target_ids

    def robot_namespace(self, robot_id: int) -> str:
        return f"/{self.current_namespace_prefix}{robot_id}"

    def publish_gather_signal(
        self,
        signal_value: int = 2,
        repeat: int = 3,
        rate_hz: float = 5.0,
        wait_connections: float = 2.0,
    ) -> bool:
        if not self.ensure_node():
            return False
        msg = UInt8()
        msg.data = int(signal_value)
        deadline = time.time() + max(0.0, float(wait_connections))
        while self.gather_pub.get_num_connections() <= 0 and time.time() < deadline and not rospy.is_shutdown():
            rospy.sleep(0.05)

        repeat_count = max(1, int(repeat))
        delay = 1.0 / max(0.1, float(rate_hz))
        for idx in range(repeat_count):
            if rospy.is_shutdown():
                return False
            self.gather_pub.publish(msg)
            if idx + 1 < repeat_count:
                rospy.sleep(delay)
        return True

    def stop_gather_replanning(self) -> bool:
        if not self.ensure_node():
            return False
        rospy.set_param("/shape_assembly/stop_path_planning", True)
        rospy.set_param("/shape_assembly/active_robot_ids", sorted(set(self.current_ids)))
        return True

    def cancel_move_base_goals(self, robot_ids: List[int]) -> bool:
        if not self.ensure_node():
            return False
        self.reconfigure_robot_subs(robot_ids)
        cancel_msg = GoalID()
        cancel_msg.stamp = rospy.Time(0)
        cancel_msg.id = ""

        any_success = False
        errors = []
        for _ in range(3):
            for rid in sorted(set(robot_ids)):
                robot_namespace = self.robot_namespace(rid)
                pub = self.robot_move_base_cancel_pubs.get(rid)
                if pub is None:
                    pub = rospy.Publisher(
                        f"{robot_namespace}/move_base/cancel",
                        GoalID,
                        queue_size=1,
                    )
                    self.robot_move_base_cancel_pubs[rid] = pub
                try:
                    pub.publish(cancel_msg)
                    any_success = True
                except Exception as exc:
                    errors.append(f"{robot_namespace} move_base cancel failed: {exc}")
            time.sleep(0.05)

        if errors:
            self.app.on_force_move_base_feedback(errors)
        return any_success

    def apply_shape_params(
        self,
        shape_type: str,
        shape_scale: float,
        robot_ids: List[int],
        gather_mission: str = "fastest",
    ) -> bool:
        if not self.ensure_node():
            return False
        normalized_ids = sorted(set(int(rid) for rid in robot_ids if int(rid) > 0))
        agent_count = len(normalized_ids)
        shape_type_value = str(shape_type).strip()
        shape_scale_value = float(shape_scale)
        mission_value = normalize_gather_mission(gather_mission)

        rospy.set_param("/robot_ids", normalized_ids)
        rospy.set_param("/num_robots", agent_count)
        rospy.set_param("/shape_type", shape_type_value)
        rospy.set_param("/shape_scale", shape_scale_value)
        rospy.set_param("/mission", mission_value)
        rospy.set_param("/fm2_gather_node/mission", mission_value)
        rospy.set_param("/shape_task_supervisor/robot_ids", normalized_ids)
        rospy.set_param("/shape_task_supervisor/agent_count", agent_count)
        rospy.set_param("/shape_task_supervisor/shape_type", shape_type_value)
        rospy.set_param("/shape_task_supervisor/shape_scale", shape_scale_value)
        return True

    def set_force_move_base(self, robot_ids: List[int], enabled: bool) -> bool:
        if not self.ensure_node():
            return False
        self.reconfigure_robot_subs(robot_ids)
        all_success = bool(robot_ids)
        errors = []
        for rid in sorted(set(robot_ids)):
            robot_namespace = self.robot_namespace(rid)
            try:
                if DynamicReconfigureClient is None:
                    raise RuntimeError("dynamic_reconfigure unavailable")
                client = DynamicReconfigureClient(f"{robot_namespace}/shape_assembly_swarm", timeout=1.0)
                config = client.update_configuration({"force_move_base_mode": bool(enabled)})
                if not isinstance(config, dict) or bool(config.get("force_move_base_mode")) != bool(enabled):
                    raise RuntimeError("controller did not confirm force_move_base_mode")
            except Exception as exc:
                all_success = False
                errors.append(f"{robot_namespace} dynreconf failed: {exc}")
        if errors:
            self.app.on_force_move_base_feedback(errors)
        return all_success

    def enter_force_move_base_mode(self, robot_ids: List[int]) -> bool:
        if not self.ensure_node():
            return False
        self.reconfigure_robot_subs(robot_ids)
        self.stop_gather_replanning()
        self.cancel_move_base_goals(robot_ids)
        success = self.set_force_move_base(robot_ids, True)
        self.stop_gather_replanning()
        return success

    def _task_cb(self, msg: ShapeTask) -> None:
        self.app.on_shape_task(msg)

    def _gather_started_cb(self, msg: UInt8) -> None:
        self.app.on_gather_started(int(msg.data))

    def _gather_signal_cb(self, msg: UInt8) -> None:
        self.app.on_gather_signal(int(msg.data))

    def _preview_center_cb(self, msg: PoseStamped) -> None:
        self.app.on_preview_center(msg)

    def _estimated_gather_cost_cb(self, msg: Float64) -> None:
        self.app.on_estimated_gather_cost(float(msg.data))

    def _odom_cb(self, _msg: Odometry, robot_id: int) -> None:
        self.app.on_robot_heartbeat(robot_id)

    def _robot_status_cb(self, msg: RobotFormationStatus, robot_id: int) -> None:
        self.app.on_robot_status(robot_id, msg)


class HostControlUI:
    def __init__(self, root: tk.Tk, config_file: Optional[Path] = None) -> None:
        self.root = root
        self.ws_root = Path(__file__).resolve().parents[3]
        self.start_host_script = self.ws_root / "start_host.sh"
        self.config_file = config_file or self.ws_root / "config" / "host_start.conf"
        self.config_snapshot = load_host_config_snapshot(self.config_file, self.ws_root)
        self.config_mtime: Optional[float] = self.config_file.stat().st_mtime if self.config_file.exists() else None
        self.host_launch_path = (
            self.ws_root
            / "src"
            / "turn_on_ws"
            / "src"
            / "turn_on_wheeltec_robot"
            / "launch"
            / "shape_assembly_host.launch"
        )
        self.launch_arg_defaults = discover_launch_arg_defaults(self.host_launch_path)
        self.host_arg_order: List[str] = []
        self.script_arg_vars: Dict[str, tk.StringVar] = {}
        self.host_arg_vars: Dict[str, tk.StringVar] = {}
        self.param_window: Optional[tk.Toplevel] = None

        self.host_process: Optional[subprocess.Popen] = None
        self.host_output_queue: "queue.Queue[str]" = queue.Queue()
        self.robot_states: Dict[int, Dict[str, object]] = {}
        self.last_task: Optional[ShapeTask] = None
        self.last_preview_center: Optional[PoseStamped] = None
        self.last_estimated_gather_cost: Optional[float] = None
        self.last_gather_started: Optional[int] = None
        self.last_gather_signal: Optional[int] = None
        self.monitored_ids: List[int] = []
        self.countdown_seconds_var = tk.StringVar(value="5")
        self.countdown_status_var = tk.StringVar(value="Countdown: idle")
        self.countdown_after_id: Optional[str] = None
        self.countdown_target_time: Optional[float] = None

        self.group_vars = {key: tk.StringVar(value=value) for key, value in {
            "mode": "single", "group_sizes": "3,3", "group_count": "2",
            "min_center_distance": "2.0", "region_radius": "0.8",
            "region_margin": "0.3", "namespace_prefix": "robot_",
        }.items()}
        self.group_state_queue = queue.Queue()
        self.group_result_var = tk.StringVar(value="分组结果：尚未计算")
        self.running_group_mode = None
        self.running_group_members = None
        self.ros = RosInterface(self)

        self.root.title("Host Control UI")
        self.root.geometry("1180x760")

        host_args = launch_args_to_dict(list(self.config_snapshot.get("host_launch_args", [])))
        fallback_defaults = parse_host_defaults(self.config_file)
        self.agent_number_var = tk.StringVar(value=host_args.get("agent_number", fallback_defaults["agent_number"]))
        self.robot_ids_var = tk.StringVar(value=host_args.get("robot_ids", fallback_defaults["robot_ids"]))
        self.shape_type_var = tk.StringVar(value=host_args.get("shape_type", fallback_defaults["shape_type"]))
        self.shape_scale_var = tk.StringVar(value=host_args.get("shape_scale", fallback_defaults["shape_scale"]))
        self.gather_mission_var = tk.StringVar(
            value=normalize_gather_mission(host_args.get("mission", fallback_defaults["mission"]))
        )
        self.master_status_var = tk.StringVar(value="ROS master: offline")
        self.host_status_var = tk.StringVar(value="Host process: idle")
        self.gather_status_var = tk.StringVar(value="Gather: unknown")
        self.task_status_var = tk.StringVar(value="Task: none")
        self.config_status_var = tk.StringVar(value="Config: loaded")
        self.force_move_base_status_var = tk.StringVar(value="Force MoveBase: unknown")
        self.last_force_move_base: Optional[bool] = None
        self._init_param_vars_from_snapshot(self.config_snapshot)

        self._build_ui()
        self._sync_agent_number_from_ids()
        self._schedule_tick()

    def _init_param_vars_from_snapshot(self, snapshot: Dict[str, object]) -> None:
        for key in SCRIPT_ARG_KEYS:
            value = str(snapshot.get(key, SCRIPT_ARG_DEFAULTS.get(key, "")) or "")
            self.script_arg_vars[key] = tk.StringVar(value=value)

        arg_values = dict(self.launch_arg_defaults)
        arg_values.update(launch_args_to_dict(list(snapshot.get("host_launch_args", []))))
        arg_values["agent_number"] = self.agent_number_var.get()
        arg_values["robot_ids"] = self.robot_ids_var.get()
        arg_values["shape_type"] = self.shape_type_var.get()
        arg_values["shape_scale"] = self.shape_scale_var.get()
        arg_values["mission"] = normalize_gather_mission(self.gather_mission_var.get())

        ordered = list(self.launch_arg_defaults.keys())
        for key in list(arg_values.keys()):
            if key not in ordered:
                ordered.append(key)
        self.host_arg_order = ordered

        self.host_arg_vars.clear()
        for key in ordered:
            if key == "agent_number":
                self.host_arg_vars[key] = self.agent_number_var
            elif key == "robot_ids":
                self.host_arg_vars[key] = self.robot_ids_var
            elif key == "shape_type":
                self.host_arg_vars[key] = self.shape_type_var
            elif key == "shape_scale":
                self.host_arg_vars[key] = self.shape_scale_var
            elif key == "mission":
                self.host_arg_vars[key] = tk.StringVar(value=normalize_gather_mission(arg_values.get(key, "fastest")))
            else:
                self.host_arg_vars[key] = tk.StringVar(value=str(arg_values.get(key, "")))

    def _sync_common_host_args_from_main_fields(self) -> None:
        if "agent_number" in self.host_arg_vars:
            self.host_arg_vars["agent_number"].set(self.agent_number_var.get().strip())
        if "robot_ids" in self.host_arg_vars:
            self.host_arg_vars["robot_ids"].set(self.robot_ids_var.get().strip())
        if "shape_type" in self.host_arg_vars:
            self.host_arg_vars["shape_type"].set(self.shape_type_var.get().strip())
        if "shape_scale" in self.host_arg_vars:
            self.host_arg_vars["shape_scale"].set(self.shape_scale_var.get().strip())
        if "mission" in self.host_arg_vars:
            self.host_arg_vars["mission"].set(normalize_gather_mission(self.gather_mission_var.get()))

    def _script_args_from_vars(self) -> Dict[str, str]:
        return {key: var.get().strip() for key, var in self.script_arg_vars.items()}

    def _host_launch_args_from_vars(self, include_empty: bool = False) -> List[str]:
        self._sync_common_host_args_from_main_fields()
        args = []
        for key in self.host_arg_order:
            var = self.host_arg_vars.get(key)
            if var is None:
                continue
            value = var.get().strip()
            if not include_empty and value == "":
                continue
            args.append(f"{key}:={value}")
        return args

    def _merged_host_launch_args(
        self,
        robot_ids: List[int],
        agent_number: int,
        shape_scale: float,
        include_empty: bool = False,
        include_publish_goal: bool = False,
    ) -> List[str]:
        current_host_args = self._host_launch_args_from_vars(include_empty=include_empty)
        override_args = [
            f"agent_number:={agent_number}",
            robot_ids_arg(robot_ids),
            f"shape_type:={self.shape_type_var.get().strip()}",
            f"shape_scale:={shape_scale}",
            f"mission:={normalize_gather_mission(self.gather_mission_var.get())}",
        ]
        if include_publish_goal:
            override_args.append("publish_goal:=true")
        return merge_launch_args(current_host_args, override_args)

    def _profile_data(self) -> Dict[str, object]:
        try:
            robot_ids = parse_robot_ids(self.robot_ids_var.get())
            agent_number = len(robot_ids)
            shape_scale = float(self.shape_scale_var.get())
            host_launch_args = launch_args_to_dict(
                self._merged_host_launch_args(
                    robot_ids,
                    agent_number,
                    shape_scale,
                    include_empty=True,
                )
            )
        except Exception:
            host_launch_args = launch_args_to_dict(self._host_launch_args_from_vars(include_empty=True))
        return {
            "group_gather": {k: v.get() for k, v in self.group_vars.items()},
            "script_args": self._script_args_from_vars(),
            "host_launch_args": host_launch_args,
        }

    def _build_ui(self) -> None:
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(2, weight=1)
        self.root.rowconfigure(3, weight=1)

        config_frame = ttk.LabelFrame(self.root, text="Experiment Config")
        config_frame.grid(row=0, column=0, sticky="nsew", padx=12, pady=(12, 6))
        for idx in range(8):
            config_frame.columnconfigure(idx, weight=1 if idx in (1, 3, 5, 7) else 0)

        ttk.Label(config_frame, text="Robot IDs").grid(row=0, column=0, sticky="w", padx=8, pady=8)
        robot_ids_entry = ttk.Entry(config_frame, textvariable=self.robot_ids_var)
        robot_ids_entry.grid(row=0, column=1, sticky="ew", padx=8, pady=8)
        robot_ids_entry.bind("<KeyRelease>", lambda _event: self._sync_agent_number_from_ids())

        ttk.Label(config_frame, text="Robot Count").grid(row=0, column=2, sticky="w", padx=8, pady=8)
        ttk.Entry(config_frame, textvariable=self.agent_number_var).grid(row=0, column=3, sticky="ew", padx=8, pady=8)

        ttk.Label(config_frame, text="Shape").grid(row=0, column=4, sticky="w", padx=8, pady=8)
        shape_box = ttk.Combobox(config_frame, textvariable=self.shape_type_var, values=SHAPE_CHOICES)
        shape_box.grid(row=0, column=5, sticky="ew", padx=8, pady=8)

        ttk.Label(config_frame, text="Scale").grid(row=0, column=6, sticky="w", padx=8, pady=8)
        ttk.Entry(config_frame, textvariable=self.shape_scale_var).grid(row=0, column=7, sticky="ew", padx=8, pady=8)

        ttk.Label(config_frame, text="Gather Goal").grid(row=1, column=0, sticky="w", padx=8, pady=(0, 8))
        mission_box = ttk.Combobox(
            config_frame,
            textvariable=self.gather_mission_var,
            values=[label for label, _value in GATHER_MISSION_CHOICES],
            state="readonly",
        )
        mission_box.grid(row=1, column=1, columnspan=3, sticky="ew", padx=8, pady=(0, 8))
        self.gather_mission_var.set(gather_mission_label(self.gather_mission_var.get()))

        ttk.Label(config_frame, text="Countdown(s)").grid(row=1, column=4, sticky="w", padx=8, pady=(0, 8))
        ttk.Entry(config_frame, textvariable=self.countdown_seconds_var, width=8).grid(
            row=1, column=5, sticky="ew", padx=8, pady=(0, 8)
        )
        ttk.Button(config_frame, text="Start Countdown", command=self._start_gather_countdown).grid(
            row=1, column=6, sticky="ew", padx=8, pady=(0, 8)
        )
        ttk.Button(config_frame, text="Cancel", command=self._cancel_gather_countdown).grid(
            row=1, column=7, sticky="ew", padx=8, pady=(0, 8)
        )

        button_frame = ttk.Frame(config_frame)
        button_frame.grid(row=2, column=0, columnspan=8, sticky="ew", padx=8, pady=(0, 8))
        for idx in range(8):
            button_frame.columnconfigure(idx, weight=1)

        ttk.Button(button_frame, text="Start Host", command=self._start_host).grid(row=0, column=0, sticky="ew", padx=4)
        ttk.Button(button_frame, text="Stop Host", command=self._stop_host).grid(row=0, column=1, sticky="ew", padx=4)
        ttk.Button(button_frame, text="Publish Shape", command=self._apply_shape).grid(row=0, column=2, sticky="ew", padx=4)
        ttk.Button(button_frame, text="Preview Gather", command=self._preview_gather).grid(row=0, column=3, sticky="ew", padx=4)
        ttk.Button(button_frame, text="Send Gather=2", command=self._send_gather_signal).grid(row=0, column=4, sticky="ew", padx=4)
        ttk.Button(button_frame, text="Refresh Monitors", command=self._refresh_monitor_ids).grid(row=0, column=5, sticky="ew", padx=4)
        ttk.Button(button_frame, text="Force MoveBase ON", command=self._force_move_base_on).grid(row=0, column=6, sticky="ew", padx=4)
        ttk.Button(button_frame, text="Force MoveBase OFF", command=self._force_move_base_off).grid(row=0, column=7, sticky="ew", padx=4)
        ttk.Button(button_frame, text="Parameters", command=self._open_param_editor).grid(row=1, column=0, columnspan=2, sticky="ew", padx=4, pady=(6, 0))
        ttk.Button(button_frame, text="Hot Reload Config", command=self._hot_reload_config).grid(row=1, column=2, columnspan=2, sticky="ew", padx=4, pady=(6, 0))
        ttk.Button(button_frame, text="Load Profile", command=self._load_profile).grid(row=1, column=4, sticky="ew", padx=4, pady=(6, 0))
        ttk.Button(button_frame, text="Save Profile", command=self._save_profile).grid(row=1, column=5, sticky="ew", padx=4, pady=(6, 0))
        ttk.Button(button_frame, text="Save Host Config", command=self._save_host_start_config).grid(row=1, column=6, columnspan=2, sticky="ew", padx=4, pady=(6, 0))

        grouping = ttk.LabelFrame(config_frame, text="分组聚集（Start Host 前选择模式）")
        grouping.grid(row=5, column=0, columnspan=8, sticky="ew", padx=8, pady=6)
        for col in range(8): grouping.columnconfigure(col, weight=1)
        ttk.Label(grouping, text="模式").grid(row=0, column=0)
        ttk.Combobox(grouping, textvariable=self.group_vars["mode"],
                     values=["single", "fixed_sizes", "kmeans"], state="readonly", width=14).grid(row=0,column=1)
        for idx, (key, label) in enumerate([
            ("group_sizes", "每组人数"), ("group_count", "K-means组数"),
            ("namespace_prefix", "机器人前缀"), ("min_center_distance", "中心最小间距(m)"),
            ("region_radius", "组区域半径(m)"), ("region_margin", "区域余量(m)")]):
            row, col = (idx+1)//4, ((idx+1)%4)*2
            ttk.Label(grouping, text=label).grid(row=row,column=col,padx=4,pady=3)
            ttk.Entry(grouping,textvariable=self.group_vars[key],width=12).grid(row=row,column=col+1)
        ttk.Label(grouping,textvariable=self.group_result_var,wraplength=1050).grid(
            row=2,column=0,columnspan=8,sticky="w",padx=4,pady=4)

        summary_frame = ttk.LabelFrame(self.root, text="Host Summary")
        summary_frame.grid(row=1, column=0, sticky="nsew", padx=12, pady=6)
        summary_frame.columnconfigure(1, weight=1)

        ttk.Label(summary_frame, textvariable=self.master_status_var).grid(row=0, column=0, sticky="w", padx=8, pady=4)
        ttk.Label(summary_frame, textvariable=self.host_status_var).grid(row=0, column=1, sticky="w", padx=8, pady=4)
        ttk.Label(summary_frame, textvariable=self.gather_status_var).grid(row=1, column=0, sticky="w", padx=8, pady=4)
        ttk.Label(summary_frame, textvariable=self.task_status_var).grid(row=1, column=1, sticky="w", padx=8, pady=4)
        ttk.Label(summary_frame, textvariable=self.config_status_var).grid(row=2, column=0, sticky="w", padx=8, pady=4)
        ttk.Label(summary_frame, textvariable=self.force_move_base_status_var).grid(row=2, column=1, sticky="w", padx=8, pady=4)
        ttk.Label(summary_frame, textvariable=self.countdown_status_var).grid(row=3, column=0, sticky="w", padx=8, pady=4)
        ttk.Label(
            summary_frame,
            text="start_host.sh -> shape_assembly_real_robot.sh -> shape_assembly_host.launch -> fm2_gather + shape_task_supervisor",
        ).grid(row=4, column=0, columnspan=2, sticky="w", padx=8, pady=(4, 8))

        table_frame = ttk.LabelFrame(self.root, text="Robot Status")
        table_frame.grid(row=2, column=0, sticky="nsew", padx=12, pady=6)
        table_frame.columnconfigure(0, weight=1)
        table_frame.rowconfigure(0, weight=1)

        columns = ("robot", "connection", "heartbeat", "phase", "task_id", "shape_active", "note")
        self.robot_table = ttk.Treeview(table_frame, columns=columns, show="headings", height=10)
        headings = {
            "robot": "Robot",
            "connection": "Connection",
            "heartbeat": "Last Msg",
            "phase": "Task Phase",
            "task_id": "Task ID",
            "shape_active": "Shape Active",
            "note": "Note",
        }
        widths = {"robot": 70, "connection": 110, "heartbeat": 90, "phase": 140, "task_id": 80, "shape_active": 100, "note": 200}
        for column in columns:
            self.robot_table.heading(column, text=headings[column])
            self.robot_table.column(column, width=widths[column], anchor="center")
        self.robot_table.grid(row=0, column=0, sticky="nsew")
        table_scrollbar = ttk.Scrollbar(table_frame, orient="vertical", command=self.robot_table.yview)
        table_scrollbar.grid(row=0, column=1, sticky="ns")
        self.robot_table.configure(yscrollcommand=table_scrollbar.set)

        log_frame = ttk.LabelFrame(self.root, text="Host Log")
        log_frame.grid(row=3, column=0, sticky="nsew", padx=12, pady=(6, 12))
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(0, weight=1)
        self.log_text = scrolledtext.ScrolledText(log_frame, wrap="word", height=12, state="disabled")
        self.log_text.grid(row=0, column=0, sticky="nsew")

    def _make_scrollable_tab(self, notebook: ttk.Notebook, title: str) -> ttk.Frame:
        outer = ttk.Frame(notebook)
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(0, weight=1)
        canvas = tk.Canvas(outer, borderwidth=0, highlightthickness=0)
        scrollbar = ttk.Scrollbar(outer, orient="vertical", command=canvas.yview)
        inner = ttk.Frame(canvas)
        inner.bind("<Configure>", lambda _event: canvas.configure(scrollregion=canvas.bbox("all")))
        window_id = canvas.create_window((0, 0), window=inner, anchor="nw")
        canvas.bind("<Configure>", lambda event: canvas.itemconfigure(window_id, width=event.width))
        canvas.configure(yscrollcommand=scrollbar.set)
        canvas.grid(row=0, column=0, sticky="nsew")
        scrollbar.grid(row=0, column=1, sticky="ns")
        notebook.add(outer, text=title)
        return inner

    def _populate_param_rows(self, parent: ttk.Frame, keys: List[str], vars_by_key: Dict[str, tk.StringVar]) -> None:
        parent.columnconfigure(1, weight=1)
        parent.columnconfigure(2, weight=1)
        ttk.Label(parent, text="Parameter").grid(row=0, column=0, sticky="w", padx=8, pady=(8, 4))
        ttk.Label(parent, text="Value").grid(row=0, column=1, sticky="ew", padx=8, pady=(8, 4))
        ttk.Label(parent, text="Default").grid(row=0, column=2, sticky="ew", padx=8, pady=(8, 4))
        for row, key in enumerate(keys, start=1):
            var = vars_by_key.get(key)
            if var is None:
                continue
            ttk.Label(parent, text=key).grid(row=row, column=0, sticky="w", padx=8, pady=3)
            ttk.Entry(parent, textvariable=var).grid(row=row, column=1, sticky="ew", padx=8, pady=3)
            default = SCRIPT_ARG_DEFAULTS.get(key, self.launch_arg_defaults.get(key, ""))
            ttk.Label(parent, text=default).grid(row=row, column=2, sticky="ew", padx=8, pady=3)

    def _open_param_editor(self) -> None:
        if self.param_window is not None and self.param_window.winfo_exists():
            self.param_window.lift()
            self.param_window.focus_force()
            return

        window = tk.Toplevel(self.root)
        window.title("Host Parameters")
        window.geometry("980x720")
        window.columnconfigure(0, weight=1)
        window.rowconfigure(0, weight=1)
        self.param_window = window
        window.protocol("WM_DELETE_WINDOW", lambda: (setattr(self, "param_window", None), window.destroy()))

        notebook = ttk.Notebook(window)
        notebook.grid(row=0, column=0, sticky="nsew", padx=10, pady=10)

        script_tab = self._make_scrollable_tab(notebook, "Start Script")
        self._populate_param_rows(script_tab, SCRIPT_ARG_KEYS, self.script_arg_vars)

        launch_tab = self._make_scrollable_tab(notebook, "Gather Launch")
        self._populate_param_rows(launch_tab, self.host_arg_order, self.host_arg_vars)

        action_frame = ttk.Frame(window)
        action_frame.grid(row=1, column=0, sticky="ew", padx=10, pady=(0, 10))
        for idx in range(5):
            action_frame.columnconfigure(idx, weight=1)
        ttk.Button(action_frame, text="Load Profile", command=self._load_profile).grid(row=0, column=0, sticky="ew", padx=4)
        ttk.Button(action_frame, text="Save Profile", command=self._save_profile).grid(row=0, column=1, sticky="ew", padx=4)
        ttk.Button(action_frame, text="Save Host Config", command=self._save_host_start_config).grid(row=0, column=2, sticky="ew", padx=4)
        ttk.Button(action_frame, text="Reload Host Config", command=self._reload_config_snapshot).grid(row=0, column=3, sticky="ew", padx=4)
        ttk.Button(action_frame, text="Close", command=window.destroy).grid(row=0, column=4, sticky="ew", padx=4)

    def _schedule_tick(self) -> None:
        self._tick()
        self.root.after(300, self._schedule_tick)

    def _tick(self) -> None:
        while not self.group_state_queue.empty():
            state = self.group_state_queue.get_nowait()
            self.group_result_var.set("分组结果：" + json.dumps(state, ensure_ascii=False))
            self._append_log("[group] " + json.dumps(state, ensure_ascii=False) + "\n")
        master_online = rosgraph.is_master_online()
        self.master_status_var.set("ROS master: online" if master_online else "ROS master: offline")
        self._update_config_status()

        if master_online and self.ros.ensure_node():
            desired_ids = self.get_configured_robot_ids()
            if (desired_ids != self.monitored_ids or
                    self.ros.current_namespace_prefix != self.get_robot_namespace_prefix()):
                self.ros.reconfigure_robot_subs(desired_ids)
                self.monitored_ids = desired_ids

        self._drain_host_output()
        self._update_host_process_status()
        self._refresh_robot_table()
        self._refresh_task_summary()

    def _sync_agent_number_from_ids(self) -> None:
        try:
            self.agent_number_var.set(str(len(parse_robot_ids(self.robot_ids_var.get()))))
        except Exception:
            pass

    def _refresh_monitor_ids(self) -> None:
        desired_ids = self.get_configured_robot_ids()
        self.monitored_ids = desired_ids
        if self.ros.node_ready:
            self.ros.reconfigure_robot_subs(desired_ids)

    def _update_config_status(self) -> None:
        if not self.config_file.exists():
            self.config_status_var.set(f"Config: missing {self.config_file}")
            return
        current_mtime = self.config_file.stat().st_mtime
        if self.config_mtime is None:
            self.config_mtime = current_mtime
        if current_mtime > (self.config_mtime + 1e-6):
            self.config_status_var.set("Config: file changed on disk, click Hot Reload Config")
        else:
            self.config_status_var.set(f"Config: synced with {self.config_file.name}")

    def get_configured_robot_ids(self) -> List[int]:
        try:
            return parse_robot_ids(self.robot_ids_var.get())
        except Exception:
            return []

    def get_robot_namespace_prefix(self) -> str:
        if self.group_vars["mode"].get() != "single":
            value = self.group_vars["namespace_prefix"].get()
        else:
            var = self.host_arg_vars.get("robot_namespace_prefix")
            value = var.get() if var is not None else "robot"
        return value.strip().strip("/") or "robot"

    def _group_config(self):
        ids = parse_robot_ids(self.robot_ids_var.get())
        mode = self.group_vars["mode"].get()
        if mode not in ("fixed_sizes", "kmeans"):
            raise ValueError("请选择 fixed_sizes 或 kmeans")
        sizes = [int(v.strip()) for v in self.group_vars["group_sizes"].get().split(",") if v.strip()]
        count = int(self.group_vars["group_count"].get())
        if mode == "fixed_sizes" and (not sizes or min(sizes) < 1 or sum(sizes) != len(ids)):
            raise ValueError("每组人数必须为正整数，总和必须等于机器人数量")
        if mode == "kmeans" and not 1 <= count <= len(ids):
            raise ValueError("K-means 组数必须在 1 和机器人数量之间")
        worm_profile = Path(self.config_file).name == "host_start.worm.conf"
        robot_radius, planning_speed = 0.25, 0.20
        if worm_profile:
            profile = self.ws_root / "config/worm_fleet/gather_param.yaml"
            robot_radius = float(yaml.safe_load(profile.read_text(encoding="utf-8"))["robot_radius"])
            if not math.isfinite(robot_radius) or robot_radius <= 0:
                raise ValueError("聚集配置中的 robot_radius 必须为正数")
            planning_speed = 0.10
        radius = float(self.group_vars["region_radius"].get())
        margin = float(self.group_vars["region_margin"].get())
        distance = float(self.group_vars["min_center_distance"].get())
        if not all(math.isfinite(v) for v in [radius,margin,distance]) or radius < robot_radius or margin < 0 or distance < 2*radius+margin:
            raise ValueError("中心间距须 >= 2×区域半径 + 余量；区域半径至少 %.2fm" % robot_radius)
        mission = normalize_gather_mission(self.gather_mission_var.get())
        if mission not in ("fastest", "energy"):
            raise ValueError("多组模式目前支持 fastest 和 energy")
        return dict(robot_ids=ids, mode=mode, group_sizes=sizes, group_count=count,
                    robot_radius=robot_radius, planning_speed=planning_speed,
                    namespace_prefix=self.group_vars["namespace_prefix"].get().strip(),
                    region_radius=radius, region_margin=margin, min_center_distance=distance,
                    shape_type=self.shape_type_var.get(), shape_scale=float(self.shape_scale_var.get()),
                    mission=mission)

    def _group_action(self, execute):
        if self.group_vars["mode"].get() == "single" and self.running_group_mode in (None, "single"):
            return False
        try:
            config = self._group_config()
            if self.running_group_mode != config["mode"]:
                raise ValueError("模式改变后请 Stop Host，再 Start Host")
            if self.running_group_members != (config["robot_ids"], config["namespace_prefix"]):
                raise ValueError("机器人编号或前缀改变后请重新启动 Host")
            if not self.ros.ensure_node():
                raise ValueError("ROS master 未就绪")
            for key,value in config.items():
                rospy.set_param("/group_gather_coordinator/"+key,value)
            if self.ros.group_pub.get_num_connections() == 0:
                raise ValueError("分组主机尚未就绪，请先 Start Host")
            self.ros.group_pub.publish(UInt8(data=2 if execute else 1))
            self.group_result_var.set("正在计算分组和中心…")
        except (ValueError, rospy.ROSException) as exc:
            messagebox.showerror("分组聚集", str(exc))
        return True

    def _start_host(self) -> None:
        if self.host_process is not None and self.host_process.poll() is None:
            messagebox.showinfo("Host Running", "start_host.sh is already running.")
            return

        try:
            robot_ids = parse_robot_ids(self.robot_ids_var.get())
            agent_number = int(self.agent_number_var.get())
            shape_scale = float(self.shape_scale_var.get())
        except Exception as exc:
            messagebox.showerror("Invalid Config", str(exc))
            return

        if agent_number != len(robot_ids):
            agent_number = len(robot_ids)
            self.agent_number_var.set(str(agent_number))
        self._sync_common_host_args_from_main_fields()

        try:
            cmd = self._build_start_host_command(robot_ids, agent_number, shape_scale)
        except (ValueError, OSError) as exc:
            messagebox.showerror("Invalid Group Config", str(exc))
            return
        self.running_group_mode = self.group_vars["mode"].get()
        self.running_group_members = (list(robot_ids), self.group_vars["namespace_prefix"].get().strip())
        env = os.environ.copy()
        if self.running_group_mode != "single":
            for key, name in [("ros_master_uri", "ROS_MASTER_URI"), ("ros_ip", "ROS_IP")]:
                value = self.script_arg_vars[key].get().strip()
                if value:
                    env[name] = value
        self.host_process = subprocess.Popen(
            cmd,
            cwd=str(self.ws_root),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
            env=env,
        )
        self._append_log("[ui] Started: {}\n".format(" ".join(cmd)))
        threading.Thread(target=self._read_host_output, daemon=True).start()

    def _build_start_host_command(self, robot_ids: List[int], agent_number: int, shape_scale: float) -> List[str]:
        if self.group_vars["mode"].get() != "single":
            config = self._group_config()
            path = self.ws_root / "config/group_gather.ui.yaml"
            path.write_text(yaml.safe_dump(config), encoding="utf-8")
            map_file = self.script_arg_vars["map_file"].get().strip()
            if map_file and not Path(map_file).is_file():
                raise ValueError("地图文件不存在：" + map_file)
            args = ["roslaunch", "formation_host", "group_gather.launch", "config:="+str(path)]
            if map_file and ("launch_map_server" not in self.script_arg_vars or self.script_arg_vars["launch_map_server"].get() == "true"):
                args += ["launch_map_server:=true", "map_file:="+map_file]
            prep = self.ws_root / "integration/network/prepare_ros_network.sh"
            return ["bash", "-c", shlex.quote(str(prep))+" && exec "+" ".join(shlex.quote(a) for a in args)]
        merged_host_args = self._merged_host_launch_args(
            robot_ids,
            agent_number,
            shape_scale,
            include_publish_goal=True,
        )

        script_args = []
        for key in SCRIPT_ARG_KEYS:
            var = self.script_arg_vars.get(key)
            value = var.get().strip() if var is not None else ""
            if value:
                script_args.append(f"{key}:={value}")

        return [str(self.start_host_script), f"config:={self.config_file}"] + script_args + merged_host_args

    def _stop_host(self) -> None:
        self._stop_host_ros_nodes()
        self._terminate_host_process_group(signal.SIGTERM)
        self._kill_matching_host_processes(signal.SIGTERM)
        if self.host_process is None or self.host_process.poll() is not None:
            self.host_process = None
        self.root.after(HOST_PROCESS_KILL_TIMEOUT_MS, self._force_kill_host_if_running)

    def _stop_host_ros_nodes(self) -> None:
        for node_name in HOST_ROS_NODES_TO_KILL:
            try:
                proc = subprocess.run(
                    ["rosnode", "kill", node_name],
                    cwd=str(self.ws_root),
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    timeout=2.0,
                )
            except (subprocess.TimeoutExpired, OSError) as exc:
                self._append_log(f"[ui] rosnode kill {node_name} failed: {exc}\n")
                continue
            output = proc.stdout.strip()
            if output:
                self._append_log(f"[ui] rosnode kill {node_name}: {output}\n")

    def _force_kill_host_if_running(self) -> None:
        self._terminate_host_process_group(signal.SIGKILL)
        self._kill_matching_host_processes(signal.SIGKILL)
        self.host_process = None
        self._cleanup_ros_master_nodes()
        self._cleanup_host_lock_if_stale()
        self.root.after(1000, self._cleanup_host_lock_if_stale)

    def _terminate_host_process_group(self, sig: signal.Signals) -> None:
        if self.host_process is None or self.host_process.poll() is not None:
            return
        try:
            os.killpg(os.getpgid(self.host_process.pid), sig)
            self._append_log(f"[ui] Sent {sig.name} to start_host.sh process group\n")
        except ProcessLookupError:
            self.host_process = None

    def _iter_host_process_candidates(self) -> List[Tuple[int, str]]:
        current_pid = os.getpid()
        ws_text = str(self.ws_root)
        result: List[Tuple[int, str]] = []
        proc_root = Path("/proc")
        for proc_dir in proc_root.iterdir():
            if not proc_dir.name.isdigit():
                continue
            pid = int(proc_dir.name)
            if pid == current_pid:
                continue
            try:
                raw = (proc_dir / "cmdline").read_bytes()
            except (FileNotFoundError, ProcessLookupError, PermissionError, OSError):
                continue
            if not raw:
                continue
            cmdline = raw.replace(b"\0", b" ").decode("utf-8", errors="replace").strip()
            if not self._is_host_process_cmdline(cmdline, ws_text):
                continue
            result.append((pid, cmdline))
        return result

    @staticmethod
    def _is_host_process_cmdline(cmdline: str, ws_text: str) -> bool:
        if "host_control_ui.py" in cmdline:
            return False
        if ws_text in cmdline and (
            "start_host.sh" in cmdline
            or "shape_assembly_real_robot.sh" in cmdline
            or "shape_assembly_host.launch" in cmdline
        ):
            return True
        if "/map_server/map_server" in cmdline and ws_text in cmdline and "/map/" in cmdline:
            return True
        return False

    def _kill_matching_host_processes(self, sig: signal.Signals) -> None:
        candidates = self._iter_host_process_candidates()
        if not candidates:
            return
        for pid, cmdline in candidates:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                continue
            except PermissionError as exc:
                self._append_log(f"[ui] Failed to send {sig.name} to pid={pid}: {exc}\n")
                continue
            short_cmd = shlex.split(cmdline)[0] if cmdline else "unknown"
            self._append_log(f"[ui] Sent {sig.name} to lingering host pid={pid} ({short_cmd})\n")

    def _cleanup_ros_master_nodes(self) -> None:
        try:
            proc = subprocess.run(
                ["rosnode", "cleanup"],
                cwd=str(self.ws_root),
                input="y\n",
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=5.0,
            )
        except (subprocess.TimeoutExpired, OSError) as exc:
            self._append_log(f"[ui] rosnode cleanup failed: {exc}\n")
            return
        output = proc.stdout.strip()
        if output:
            self._append_log(f"[ui] rosnode cleanup: {output}\n")

    def _cleanup_host_lock_if_stale(self) -> None:
        if not HOST_LOCK_FILE.exists():
            return
        try:
            pid_text = HOST_LOCK_FILE.read_text(encoding="utf-8").strip()
            pid = int(pid_text)
        except (OSError, ValueError):
            pid = -1
        if pid > 0:
            try:
                os.kill(pid, 0)
                return
            except ProcessLookupError:
                pass
            except PermissionError:
                return
        try:
            HOST_LOCK_FILE.unlink()
            self._append_log(f"[ui] Removed stale host lock {HOST_LOCK_FILE}\n")
        except OSError as exc:
            self._append_log(f"[ui] Failed to remove stale host lock {HOST_LOCK_FILE}: {exc}\n")

    def _apply_shape(self) -> None:
        if self._group_action(True):
            return
        try:
            shape_scale = float(self.shape_scale_var.get())
        except ValueError as exc:
            messagebox.showerror("Invalid Shape Scale", str(exc))
            return
        robot_ids = self.get_configured_robot_ids()
        if not robot_ids:
            messagebox.showwarning("No Robots", "Configured robot_ids is empty or invalid.")
            return
        if not self.ros.apply_shape_params(
            self.shape_type_var.get(),
            shape_scale,
            robot_ids,
            self.gather_mission_var.get(),
        ):
            messagebox.showwarning("ROS Offline", "ROS master or shape_task_supervisor is not ready.")
            return
        if not self.ros.publish_gather_signal():
            messagebox.showwarning("ROS Offline", "ROS master is not ready. Cannot publish /gather_signal.")
            return
        self._append_log(
            "[ui] Applied shape params: type={} scale={:.3f} mission={}\n".format(
                self.shape_type_var.get().strip(),
                shape_scale,
                normalize_gather_mission(self.gather_mission_var.get()),
            )
        )
        self._append_log("[ui] Published /gather_signal = 2 (shape publish)\n")

    def _preview_gather(self) -> None:
        if self._group_action(False):
            return
        try:
            shape_scale = float(self.shape_scale_var.get())
        except ValueError as exc:
            messagebox.showerror("Invalid Shape Scale", str(exc))
            return
        robot_ids = self.get_configured_robot_ids()
        if not robot_ids:
            messagebox.showwarning("No Robots", "Configured robot_ids is empty or invalid.")
            return
        if not self.ros.apply_shape_params(
            self.shape_type_var.get(),
            shape_scale,
            robot_ids,
            self.gather_mission_var.get(),
        ):
            messagebox.showwarning("ROS Offline", "ROS master or shape_task_supervisor is not ready.")
            return
        if not self.ros.publish_gather_signal(signal_value=3, repeat=1, wait_connections=2.0):
            messagebox.showwarning("ROS Offline", "ROS master is not ready. Cannot publish /gather_signal.")
            return
        self._append_log(
            "[ui] Requested FM2 preview: type={} scale={:.3f} mission={}; no move_base goals will be sent.\n".format(
                self.shape_type_var.get().strip(),
                shape_scale,
                normalize_gather_mission(self.gather_mission_var.get()),
            )
        )
        self._append_log(
            "[ui] Inspect preview topics in RViz: /fm2_gather/preview_center, "
            "/fm2_gather/arrival_time/combined, /fm2_gather/preview_path/robot<N>. "
            "After checking, click Send Gather=2 to start real gather.\n"
        )

    def _send_gather_signal(self) -> None:
        if self._group_action(True):
            return
        try:
            shape_scale = float(self.shape_scale_var.get())
        except ValueError as exc:
            messagebox.showerror("Invalid Shape Scale", str(exc))
            return
        robot_ids = self.get_configured_robot_ids()
        if not robot_ids:
            messagebox.showwarning("No Robots", "Configured robot_ids is empty or invalid.")
            return
        if not self.ros.apply_shape_params(
            self.shape_type_var.get(),
            shape_scale,
            robot_ids,
            self.gather_mission_var.get(),
        ):
            messagebox.showwarning("ROS Offline", "ROS master or shape_task_supervisor is not ready.")
            return
        if not self.ros.publish_gather_signal():
            messagebox.showwarning("ROS Offline", "ROS master is not ready. Cannot publish /gather_signal.")
            return
        self._append_log(
            "[ui] Applied shape params: type={} scale={:.3f} mission={}\n".format(
                self.shape_type_var.get().strip(),
                shape_scale,
                normalize_gather_mission(self.gather_mission_var.get()),
            )
        )
        self._append_log("[ui] Published /gather_signal = 2\n")

    def _start_gather_countdown(self) -> None:
        try:
            seconds = float(self.countdown_seconds_var.get())
        except ValueError as exc:
            messagebox.showerror("Invalid Countdown", str(exc))
            return
        if seconds < 0.0:
            messagebox.showerror("Invalid Countdown", "countdown seconds must be >= 0")
            return

        self._cancel_gather_countdown(log_cancel=False)
        if seconds <= 0.0:
            self.countdown_status_var.set("Countdown: sending now")
            self._append_log("[ui] Countdown is 0s, sending /gather_signal = 2 now\n")
            self._send_gather_signal()
            self.countdown_status_var.set("Countdown: done")
            return

        self.countdown_target_time = time.monotonic() + seconds
        self._append_log("[ui] Gather countdown started: {:.1f}s\n".format(seconds))
        self._tick_gather_countdown()

    def _cancel_gather_countdown(self, log_cancel: bool = True) -> None:
        if self.countdown_after_id is not None:
            try:
                self.root.after_cancel(self.countdown_after_id)
            except tk.TclError:
                pass
            self.countdown_after_id = None
        was_active = self.countdown_target_time is not None
        self.countdown_target_time = None
        if was_active:
            self.countdown_status_var.set("Countdown: cancelled")
            if log_cancel:
                self._append_log("[ui] Gather countdown cancelled\n")
        elif log_cancel:
            self.countdown_status_var.set("Countdown: idle")

    def _tick_gather_countdown(self) -> None:
        if self.countdown_target_time is None:
            return
        remaining = self.countdown_target_time - time.monotonic()
        if remaining <= 0.0:
            self.countdown_after_id = None
            self.countdown_target_time = None
            self.countdown_status_var.set("Countdown: sending gather=2")
            self._append_log("[ui] Gather countdown reached zero, sending /gather_signal = 2\n")
            self._send_gather_signal()
            self.countdown_status_var.set("Countdown: done")
            return

        self.countdown_status_var.set("Countdown: {:.1f}s".format(remaining))
        self.countdown_after_id = self.root.after(200, self._tick_gather_countdown)

    def _set_force_move_base(self, enabled: bool) -> None:
        robot_ids = self.get_configured_robot_ids()
        if not robot_ids:
            messagebox.showwarning("No Robots", "Configured robot_ids is empty or invalid.")
            return
        if enabled:
            success = self.ros.enter_force_move_base_mode(robot_ids)
        else:
            success = self.ros.set_force_move_base(robot_ids, enabled)

        if not success:
            self.last_force_move_base = None
            self.force_move_base_status_var.set("Force MoveBase: unknown")
            messagebox.showwarning(
                "Force MoveBase Incomplete",
                "Some robots did not confirm force_move_base_mode. Check Host Log for the affected robots.",
            )
            return
        self.last_force_move_base = bool(enabled)
        state = "ON" if enabled else "OFF"
        self.force_move_base_status_var.set(f"Force MoveBase: {state}")
        if enabled:
            self._append_log(
                "[ui] Stopped gather replanning, cancelled move_base goals, then set force_move_base_mode=true for robots {}\n".format(
                    robot_ids
                )
            )
        else:
            self._append_log("[ui] Set force_move_base_mode=false for robots {}\n".format(robot_ids))

    def _force_move_base_on(self) -> None:
        self._set_force_move_base(True)

    def _force_move_base_off(self) -> None:
        self._set_force_move_base(False)

    def _apply_profile_data(self, data: Dict[str, object]) -> None:
        for key, value in data.get("group_gather", {}).items():
            if key in self.group_vars:
                self.group_vars[key].set(str(value))
        script_args = data.get("script_args", {})
        if isinstance(script_args, dict):
            for key, value in script_args.items():
                if key not in self.script_arg_vars:
                    self.script_arg_vars[key] = tk.StringVar(value="")
                self.script_arg_vars[key].set(str(value))

        host_args = data.get("host_launch_args", {})
        if isinstance(host_args, list):
            host_args = launch_args_to_dict([str(item) for item in host_args])
        if isinstance(host_args, dict):
            for key, value in host_args.items():
                if key not in self.host_arg_order:
                    self.host_arg_order.append(str(key))
                if key not in self.host_arg_vars:
                    self.host_arg_vars[str(key)] = tk.StringVar(value="")
                self.host_arg_vars[str(key)].set(str(value))

        self._sync_agent_number_from_ids()
        self._sync_common_host_args_from_main_fields()
        self._refresh_monitor_ids()

    def _load_profile(self) -> None:
        path = filedialog.askopenfilename(
            title="Load host parameter profile",
            initialdir=str(self.ws_root / "config"),
            filetypes=[("JSON profiles", "*.json"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            data = json.loads(Path(path).read_text(encoding="utf-8"))
            if not isinstance(data, dict):
                raise ValueError("profile root must be a JSON object")
            self._apply_profile_data(data)
        except Exception as exc:
            messagebox.showerror("Load Profile Failed", str(exc))
            return
        self._append_log("[ui] Loaded parameter profile: {}\n".format(path))

    def _save_profile(self) -> None:
        path = filedialog.asksaveasfilename(
            title="Save host parameter profile",
            initialdir=str(self.ws_root / "config"),
            defaultextension=".json",
            filetypes=[("JSON profiles", "*.json"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            Path(path).write_text(json.dumps(self._profile_data(), indent=2, sort_keys=True) + "\n", encoding="utf-8")
        except Exception as exc:
            messagebox.showerror("Save Profile Failed", str(exc))
            return
        self._append_log("[ui] Saved parameter profile: {}\n".format(path))

    def _save_host_start_config(self) -> None:
        try:
            robot_ids = parse_robot_ids(self.robot_ids_var.get())
            agent_number = len(robot_ids)
            self.agent_number_var.set(str(agent_number))
            shape_scale = float(self.shape_scale_var.get())
            write_host_config(
                self.config_file,
                self._script_args_from_vars(),
                self._merged_host_launch_args(
                    robot_ids,
                    agent_number,
                    shape_scale,
                    include_empty=False,
                ),
            )
            self.config_snapshot = load_host_config_snapshot(self.config_file, self.ws_root)
            self.config_mtime = self.config_file.stat().st_mtime if self.config_file.exists() else None
        except Exception as exc:
            messagebox.showerror("Save Config Failed", str(exc))
            return
        self._append_log("[ui] Saved active parameters to {}\n".format(self.config_file))

    def _reload_config_snapshot(self) -> None:
        self.config_snapshot = load_host_config_snapshot(self.config_file, self.ws_root)
        self.config_mtime = self.config_file.stat().st_mtime if self.config_file.exists() else None
        host_args = launch_args_to_dict(list(self.config_snapshot.get("host_launch_args", [])))
        fallback_defaults = parse_host_defaults(self.config_file)
        self.agent_number_var.set(host_args.get("agent_number", fallback_defaults["agent_number"]))
        self.robot_ids_var.set(host_args.get("robot_ids", fallback_defaults["robot_ids"]))
        self.shape_type_var.set(host_args.get("shape_type", fallback_defaults["shape_type"]))
        self.shape_scale_var.set(host_args.get("shape_scale", fallback_defaults["shape_scale"]))
        self.gather_mission_var.set(gather_mission_label(host_args.get("mission", fallback_defaults["mission"])))
        self._init_param_vars_from_snapshot(self.config_snapshot)
        if self.param_window is not None and self.param_window.winfo_exists():
            self.param_window.destroy()
            self.param_window = None
        self._sync_agent_number_from_ids()
        self._refresh_monitor_ids()
        self._append_log("[ui] Reloaded config from {}\n".format(self.config_file))

    def _hot_reload_config(self) -> None:
        was_running = self.host_process is not None and self.host_process.poll() is None
        self._reload_config_snapshot()
        if not was_running:
            return

        self._append_log("[ui] Host is running, restart to apply startup-only params (for example robot_ids)\n")
        self._stop_host()
        deadline = time.time() + 8.0
        while self.host_process is not None and self.host_process.poll() is None and time.time() < deadline:
            self.root.update()
            time.sleep(0.05)
        self._start_host()

    def _read_host_output(self) -> None:
        if self.host_process is None or self.host_process.stdout is None:
            return
        for line in self.host_process.stdout:
            self.host_output_queue.put(line)

    def _drain_host_output(self) -> None:
        while True:
            try:
                line = self.host_output_queue.get_nowait()
            except queue.Empty:
                break
            self._append_log(line)

    def _append_log(self, text: str) -> None:
        self.log_text.configure(state="normal")
        self.log_text.insert("end", text)
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _update_host_process_status(self) -> None:
        if self.host_process is None:
            self.host_status_var.set("Host process: idle")
            return
        code = self.host_process.poll()
        if code is None:
            self.host_status_var.set(f"Host process: running (pid={self.host_process.pid})")
        else:
            self.host_status_var.set(f"Host process: exited ({code})")

    def _refresh_robot_table(self) -> None:
        desired_ids = self.get_configured_robot_ids()
        now = time.time()
        existing = set(self.robot_table.get_children())
        wanted = {str(rid) for rid in desired_ids}
        for item in sorted(existing - wanted):
            self.robot_table.delete(item)

        for rid in desired_ids:
            item_id = str(rid)
            state = self.robot_states.setdefault(rid, {})
            last_heartbeat = float(state.get("last_heartbeat", 0.0) or 0.0)
            age = now - last_heartbeat if last_heartbeat > 0.0 else None
            if age is None:
                connection = "No Msg"
                age_text = "-"
            elif age <= CONNECTION_TIMEOUT_SEC:
                connection = "Online"
                age_text = "{:.1f}s".format(age)
            elif age <= STALE_TIMEOUT_SEC:
                connection = "Stale"
                age_text = "{:.1f}s".format(age)
            else:
                connection = "Offline"
                age_text = "{:.1f}s".format(age)

            phase = state.get("phase_label", "-")
            task_id = str(state.get("task_id", "-"))
            shape_active = "Yes" if state.get("shape_active", False) else "No"
            note = str(state.get("note", "-"))
            values = (rid, connection, age_text, phase, task_id, shape_active, note)
            if item_id in existing:
                self.robot_table.item(item_id, values=values)
            else:
                self.robot_table.insert("", "end", iid=item_id, values=values)

    def _refresh_task_summary(self) -> None:
        if self.last_force_move_base is None:
            self.force_move_base_status_var.set("Force MoveBase: unknown")
        elif self.last_force_move_base:
            self.force_move_base_status_var.set("Force MoveBase: ON")
        else:
            self.force_move_base_status_var.set("Force MoveBase: OFF")
        if self.last_gather_started == 1:
            self.gather_status_var.set("Gather: started")
        elif self.last_gather_started == 0:
            if self.last_gather_signal == 3:
                self.gather_status_var.set("Gather: preview requested")
            else:
                self.gather_status_var.set("Gather: idle")
        elif self.last_gather_signal == 2:
            self.gather_status_var.set("Gather: compute requested")
        elif self.last_gather_signal == 3:
            self.gather_status_var.set("Gather: preview requested")
        else:
            self.gather_status_var.set("Gather: unknown")

        if self.last_task is None:
            if self.last_preview_center is not None:
                center = self.last_preview_center.pose.position
                cost = (
                    " cost={:.3f}".format(self.last_estimated_gather_cost)
                    if self.last_estimated_gather_cost is not None
                    else ""
                )
                self.task_status_var.set(
                    "Preview: center=({:.2f}, {:.2f}){}".format(center.x, center.y, cost)
                )
            else:
                self.task_status_var.set("Task: none")
            return

        center = self.last_task.center.position
        heading_deg = self.last_task.shape_heading * 180.0 / 3.141592653589793
        self.task_status_var.set(
            "Task: id={} shape={} scale={:.2f} center=({:.2f}, {:.2f}) heading={:.1f}deg replan={}".format(
                self.last_task.task_id,
                self.last_task.shape_type,
                self.last_task.shape_scale,
                center.x,
                center.y,
                heading_deg,
                str(bool(self.last_task.replan)).lower(),
            )
        )

    def on_shape_task(self, msg: ShapeTask) -> None:
        self.last_task = msg

    def on_gather_started(self, value: int) -> None:
        self.last_gather_started = value

    def on_gather_signal(self, value: int) -> None:
        self.last_gather_signal = value

    def on_preview_center(self, msg: PoseStamped) -> None:
        self.last_preview_center = msg
        center = msg.pose.position
        self._append_log(
            "[ui] FM2 preview center: ({:.3f}, {:.3f}) frame={}\n".format(
                center.x,
                center.y,
                msg.header.frame_id or "map",
            )
        )

    def on_estimated_gather_cost(self, value: float) -> None:
        self.last_estimated_gather_cost = value

    def on_robot_heartbeat(self, robot_id: int) -> None:
        state = self.robot_states.setdefault(robot_id, {})
        state["last_heartbeat"] = time.time()

    def on_robot_status(self, robot_id: int, msg: RobotFormationStatus) -> None:
        state = self.robot_states.setdefault(robot_id, {})
        state["last_heartbeat"] = time.time()
        state["task_id"] = int(msg.task_id)
        state["phase"] = int(msg.phase)
        state["phase_label"] = PHASE_LABELS.get(int(msg.phase), f"Phase{int(msg.phase)}")
        state["shape_active"] = bool(msg.shape_active)
        state["note"] = msg.note or "-"

    def on_force_move_base_feedback(self, errors: List[str]) -> None:
        if not errors:
            return
        self._append_log("[ui] force_move_base warnings:\n")
        for item in errors:
            self._append_log(f"  - {item}\n")

    def on_close(self) -> None:
        self._stop_host()
        self.root.destroy()


def main() -> int:
    parser = argparse.ArgumentParser(description="Control the host gathering process")
    parser.add_argument("--config", type=Path, help="Host start configuration file")
    args = parser.parse_args()
    config_file = args.config.expanduser().resolve() if args.config else None
    if config_file is not None and not config_file.is_file():
        parser.error(f"config file not found: {config_file}")
    root = tk.Tk()
    app = HostControlUI(root, config_file=config_file)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
