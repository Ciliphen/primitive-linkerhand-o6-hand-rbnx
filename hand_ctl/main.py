#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""LinkerHand O6 primitive — six-axis dexterous hand over Modbus RTU (RS485).

Implements the GLOBAL joint-level `robonix/primitive/hand/*` contracts, served
over gRPC:

  robonix/primitive/hand/driver                   rpc   lifecycle (via on_init)
  robonix/primitive/hand/info                     rpc   axis layout (JointInfo[])
  robonix/primitive/hand/move_joint               rpc   set axis positions by name
  robonix/primitive/hand/set_joint_speed_limits   rpc   per-axis speed limit by name
  robonix/primitive/hand/set_joint_torque_limits  rpc   per-axis torque limit by name
  robonix/primitive/hand/get_state                rpc   read current axis positions [0,1]

Relationship to the sibling package
-----------------------------------
syswonder/primitive-linkerbot-linker_hand_o6-hand-rbnx implements the same
contracts for the same hand, over CAN. This package exists because the hand on
this robot is wired to a USB-RS485 adapter and speaks Modbus RTU. Everything a
consumer can observe — axis names, axis order, units, accept/reject semantics,
which contracts are and are not served — is deliberately IDENTICAL, so the two
are interchangeable on atlas and a consumer cannot tell them apart.

That is why `state_joint` / `state_finger` are NOT served here. They are
topic_out contracts whose IDL is `hand/msg/*.msg`, which lives in the robonix
source as a codegen search root, not as a buildable ROS package — serving them
would mean vendoring a copy of that IDL and colcon-building it, i.e. owning a
fork of a global contract that would silently drift. The CAN sibling reaches the
same conclusion for the same reason, and exposes readback as `get_state`
instead. We do the same: `get_state` is the axis-level, on-demand equivalent of
the stream.

Units — the one thing that silently breaks if wrong
---------------------------------------------------
Everything crossing the gRPC surface is normalized [0,1] per axis:
  position  0 = open / 1 = closed
  speed     0 = slowest / 1 = fastest
  torque    0 = least / 1 = most

The O6 firmware speaks raw 0–255, and **position is inverted against the
contract** (255 = fully open, 0 = fully closed — upstream's O6_positions.yaml
has "张开" all-255 and "握拳" near-0). Speed and torque are NOT inverted.
So `_pos_to_raw` is `255 * (1 - v)` while speed/torque are `255 * v`. Getting
the position polarity backwards opens the hand when told to close, which is why
the conversion lives in exactly two functions and nowhere else.
"""
from __future__ import annotations

import json
import logging
import math
import os
import sys
import threading
import time
from pathlib import Path
from typing import Any, Optional

from robonix_api import Err, Ok, Primitive

logging.basicConfig(
    level=os.environ.get("HAND_LOG_LEVEL", "INFO"),
    format="[hand] %(message)s",
)
log = logging.getLogger("hand")

hand_ctl = Primitive(id="linkerhand_o6", namespace="robonix/primitive/hand")

_pkg_root: Path = Path(__file__).resolve().parent.parent

# ── axis layout ───────────────────────────────────────────────────────────────
# Firmware register/byte order for the O6. This IS the wire order the backend
# expects; a mismatch drives the wrong fingers, so it is asserted, not trusted.
AXIS_NAMES = [
    "thumb_cmc_pitch",
    "thumb_cmc_yaw",
    "index_mcp_pitch",
    "middle_mcp_pitch",
    "ring_mcp_pitch",
    "pinky_mcp_pitch",
]
# (name, finger, type, joint_index, description) — JointInfo.msg semantics:
# bend 0=extended/1=flexed, oppose 0=neutral/1=full opposition.
_AXES = [
    ("thumb_cmc_pitch",  "thumb",  "bend",   0, "拇指掌指关节屈曲：0=伸直, 1=屈曲"),
    ("thumb_cmc_yaw",    "thumb",  "oppose", 0, "拇指对掌/侧摆：0=中立, 1=完全对掌"),
    ("index_mcp_pitch",  "index",  "bend",   0, "食指掌指关节屈曲：0=伸直, 1=屈曲"),
    ("middle_mcp_pitch", "middle", "bend",   0, "中指掌指关节屈曲：0=伸直, 1=屈曲"),
    ("ring_mcp_pitch",   "ring",   "bend",   0, "无名指掌指关节屈曲：0=伸直, 1=屈曲"),
    ("pinky_mcp_pitch",  "pinky",  "bend",   0, "小指掌指关节屈曲：0=伸直, 1=屈曲"),
]
_NUM = len(AXIS_NAMES)
_NAME2IDX = {name: i for i, name in enumerate(AXIS_NAMES)}
assert [a[0] for a in _AXES] == AXIS_NAMES, "axis layout drift"

_RAW_MAX = 255


def _clamp01(v: float) -> float:
    return 0.0 if v < 0.0 else (1.0 if v > 1.0 else float(v))


def _pos_to_raw(v: float) -> int:
    """Contract position [0,1] -> firmware 0-255. INVERTED (1=closed=raw 0)."""
    return int(round(_RAW_MAX * (1.0 - _clamp01(v))))


def _raw_to_pos(raw: float) -> float:
    """Firmware 0-255 -> contract position [0,1]. INVERTED."""
    return _clamp01(1.0 - float(raw) / _RAW_MAX)


def _lim_to_raw(v: float) -> int:
    """Contract limit [0,1] -> firmware 0-255. NOT inverted (speed/torque)."""
    return int(round(_RAW_MAX * _clamp01(v)))


def _raw_to_lim(raw: float) -> float:
    return _clamp01(float(raw) / _RAW_MAX)


# ── shared state ──────────────────────────────────────────────────────────────
_lock = threading.Lock()
_initialized = False
_activated = False
_cfg: dict[str, Any] = {}
_hand: Optional["HandLink"] = None
# Last commanded target (6-vector, [0,1]). "Unlisted axes hold their current
# target" is implemented by overlaying onto this.
_targets = [0.0] * _NUM

import hand_pb2  # noqa: E402  (codegen output, on sys.path via the Primitive ctor)


# ── the Modbus adapter ────────────────────────────────────────────────────────
class HandLink:
    """Thin adapter over the vendor LinkerHandApi, speaking RAW firmware units.

    Everything above this class works in contract units; everything below works
    in firmware 0-255. That boundary is the whole reason this class exists.
    """

    def __init__(self, cfg: dict[str, Any]):
        self.lock = threading.Lock()
        self.last_error: Optional[str] = None

        api_cls = _import_sdk(str(cfg.get("sdk_path", "") or ""))
        self.hand_type = str(cfg.get("hand_type", "right")).lower()
        self.hand_joint = str(cfg.get("hand_joint", "O6")).upper()
        self.modbus_port = str(cfg.get("modbus_port", "/dev/ttyUSB0") or "")
        self.is_modbus = bool(self.modbus_port)

        if self.is_modbus and not os.path.exists(self.modbus_port):
            raise FileNotFoundError(
                f"Modbus port {self.modbus_port} not found. Is the USB-RS485 "
                f"adapter plugged in? Inside the container this only exists if "
                f"docker was started with -v /dev:/dev."
            )

        log.info("opening LinkerHand %s %s over %s",
                 self.hand_type, self.hand_joint,
                 f"Modbus {self.modbus_port}" if self.is_modbus
                 else f"CAN {cfg.get('can_channel', 'can0')}")
        # LinkerHandApi.__init__ does blocking register reads (version + serial),
        # so a hand that is powered off or mis-wired hangs or raises here rather
        # than returning a handle we could probe later.
        self.api = api_cls(
            hand_type=self.hand_type,
            hand_joint=self.hand_joint,
            modbus=self.modbus_port or "None",
            can=str(cfg.get("can_channel", "can0")),
        )

        speed = cfg.get("speed") or [_RAW_MAX] * _NUM
        torque = cfg.get("torque") or [200] * _NUM
        self.api.set_speed(speed=[int(v) for v in speed])
        self.api.set_torque(torque=[int(v) for v in torque])
        log.info("initial speed=%s torque=%s", speed, torque)

    def read_raw(self) -> list[int]:
        """All six axis positions in firmware units. Raises on failure."""
        with self.lock:
            values = self.api.get_state()
        if not values or len(values) < _NUM:
            raise RuntimeError(f"short state read: {values!r}")
        return [int(v) for v in values[:_NUM]]

    def write_raw(self, raw: list[int]) -> None:
        """Write all six axis positions in ONE Modbus frame (atomic on wire)."""
        if len(raw) != _NUM:
            raise ValueError(f"expected {_NUM} axis values, got {len(raw)}")
        with self.lock:
            self.api.finger_move(pose=list(raw))

    def set_speed_raw(self, raw: list[int]) -> None:
        with self.lock:
            self.api.set_speed(speed=list(raw))

    def set_torque_raw(self, raw: list[int]) -> None:
        with self.lock:
            self.api.set_torque(torque=list(raw))

    def read_speed_raw(self) -> list[int]:
        try:
            with self.lock:
                values = self.api.get_speed()
            return [int(v) for v in (values or [])[:_NUM]]
        except Exception:  # noqa: BLE001
            return []

    def read_torque_raw(self) -> list[int]:
        try:
            with self.lock:
                values = self.api.get_torque()
            return [int(v) for v in (values or [])[:_NUM]]
        except Exception:  # noqa: BLE001
            return []

    def close(self) -> None:
        """Release the serial port.

        NOT api.close_can(): that method references the bare name `modbus`,
        which is a parameter of __init__ and therefore out of scope in the
        method body — calling it raises NameError. The SDK's own rs485 handle
        is what owns the port. (roboarm's arm/linker_hand.py works around the
        same bug.)
        """
        if self.is_modbus:
            try:
                self.api.hand.close()
            except Exception as e:  # noqa: BLE001
                log.debug("hand.close(): %s", e)
            return
        try:
            self.api.close_can()
        except Exception as e:  # noqa: BLE001
            log.debug("close_can(): %s", e)


def _import_sdk(sdk_path: str):
    """Import LinkerHandApi, optionally from a repo checkout on disk.

    The SDK is not a pip package: it ships as a source tree (roboarm vendors it
    at third_party/linkerhand-python-sdk, which lands in the container through
    the repo mount).
    """
    if sdk_path:
        sdk_path = os.path.expanduser(sdk_path)
        if not os.path.isdir(sdk_path):
            raise FileNotFoundError(f"LinkerHand SDK path does not exist: {sdk_path}")
        if sdk_path not in sys.path:
            sys.path.insert(0, sdk_path)
    from LinkerHand.linker_hand_api import LinkerHandApi

    return LinkerHandApi


# ── request helpers ───────────────────────────────────────────────────────────
def _overlay(base: list[float], items) -> tuple[Optional[list[float]], Optional[str]]:
    """Overlay {name,value} items onto a copy of `base`.

    Rejects — never clamps — per the move_joint / set_*_limits contract: empty
    request, unknown name, duplicate name, non-finite or out-of-[0,1] value.
    Clamping would silently drive an axis somewhere the caller did not ask for.
    """
    if not items:
        return None, "empty request: no axes listed"
    out = list(base)
    seen = set()
    for it in items:
        name = str(it.name)
        val = float(it.value)
        if name not in _NAME2IDX:
            return None, f"unknown axis name: {name!r} (known: {AXIS_NAMES})"
        if name in seen:
            return None, f"duplicate axis name: {name!r}"
        seen.add(name)
        if not math.isfinite(val) or val < 0.0 or val > 1.0:
            return None, f"value out of range [0,1] for {name!r}: {val}"
        out[_NAME2IDX[name]] = val
    return out, None


def _not_ready_response(ctor, what: str):
    return ctor(ok=False, message=f"hand not initialized — {what}")


# ── lifecycle ─────────────────────────────────────────────────────────────────
@hand_ctl.on_init
def init(cfg):
    """REGISTERED → INACTIVE. Validate cfg + cache. No serial, no hardware."""
    global _initialized, _cfg
    with _lock:
        if _initialized:
            return Ok()
    cfg = cfg or {}
    if isinstance(cfg, str):
        try:
            cfg = json.loads(cfg) if cfg else {}
        except json.JSONDecodeError as e:
            return Err(f"bad config_json: {e}")

    hand_joint = str(cfg.get("hand_joint", "O6")).upper()
    if hand_joint != "O6":
        return Err(
            f"this package is O6-specific (axis layout + register map); "
            f"hand_joint={hand_joint!r} would need its own driver"
        )
    try:
        timeout = float(cfg.get("sentinel_timeout_s", 30.0))
        if timeout <= 0:
            return Err(f"sentinel_timeout_s must be > 0, got {timeout}")
    except (TypeError, ValueError) as e:
        return Err(f"sentinel_timeout_s not numeric: {e}")

    _cfg = dict(cfg)
    with _lock:
        _initialized = True
    log.info("CMD_INIT ok (hand=%s %s, modbus=%s)",
             cfg.get("hand_type", "right"), hand_joint,
             cfg.get("modbus_port", "/dev/ttyUSB0"))
    return Ok()


@hand_ctl.on_activate
def activate():
    """INACTIVE → ACTIVE. Open the port and prove the hand answers."""
    global _hand, _activated
    if _activated:
        return Ok()
    cfg = _cfg
    timeout = float(cfg.get("sentinel_timeout_s", 30.0))

    try:
        _hand = HandLink(cfg)
    except FileNotFoundError as e:
        return Err(str(e))
    except Exception as e:  # noqa: BLE001
        return Err(
            f"open LinkerHand failed: {e}. Is the hand powered, the USB-RS485 "
            f"adapter on {cfg.get('modbus_port', '/dev/ttyUSB0')}, and the slave "
            f"id right for this hand (right=0x27, left=0x28)?"
        )

    # The first axis read is the proof the Modbus link is alive — a port that
    # opened is not a hand that answers.
    deadline = time.monotonic() + timeout
    last_err = None
    while time.monotonic() < deadline:
        try:
            raw = _hand.read_raw()
            log.info("first state read ok: raw=%s -> [0,1]=%s",
                     raw, [round(_raw_to_pos(v), 3) for v in raw])
            _targets[:] = [_raw_to_pos(v) for v in raw]
            last_err = None
            break
        except Exception as e:  # noqa: BLE001
            last_err = str(e)
            time.sleep(0.5)
    else:
        _teardown()
        return Err(
            f"no axis state within {timeout:.0f}s on "
            f"{cfg.get('modbus_port', '/dev/ttyUSB0')} (last error: {last_err})"
        )

    _activated = True
    log.info("CMD_ACTIVATE ok")
    return Ok()


def _teardown() -> None:
    global _hand
    if _hand is not None:
        _hand.close()
        _hand = None


@hand_ctl.on_deactivate
def deactivate():
    global _activated
    _teardown()
    _activated = False
    log.info("CMD_DEACTIVATE ok")
    return Ok()


@hand_ctl.on_shutdown
def shutdown():
    _teardown()
    log.info("CMD_SHUTDOWN ok")
    return Ok()


# ── gRPC handlers (global hand contracts) ────────────────────────────────────
@hand_ctl.grpc("robonix/primitive/hand/info")
def info(request, context):
    """Control-axis layout. Call before driving axes — move_joint addresses axes
    by the `name` returned here. Contract: primitive/hand/info."""
    _ = request, context
    if _hand is None:
        return _not_ready_response(hand_pb2.GetHandInfo_Response,
                                   "CMD_INIT/ACTIVATE failed or never ran")
    joints = [
        hand_pb2.JointInfo(finger=finger, type=typ, joint_index=ji,
                           name=name, description=desc)
        for (name, finger, typ, ji, desc) in _AXES
    ]
    return hand_pb2.GetHandInfo_Response(ok=True, message="", joints=joints)


@hand_ctl.grpc("robonix/primitive/hand/get_state")
def get_state(request, context):
    """Current axis positions, [0,1] with 1 = closed, in AXIS_NAMES order.

    Package-local extension, matching the CAN sibling: the global
    `primitive/hand/state_joint` is topic_out over `hand/msg/JointState`, which
    would require vendoring that IDL as a buildable ROS package (see the module
    docstring). This is the on-demand equivalent."""
    _ = request, context
    if _hand is None:
        return _not_ready_response(hand_pb2.GetState_Response, "hand not initialized")
    try:
        raw = _hand.read_raw()
    except Exception as exc:  # noqa: BLE001
        return hand_pb2.GetState_Response(ok=False, message=f"read failed: {exc}")
    return hand_pb2.GetState_Response(
        ok=True, message="",
        joints=[hand_pb2.JointValue(name=n, value=_raw_to_pos(v))
                for n, v in zip(AXIS_NAMES, raw)],
    )


@hand_ctl.grpc("robonix/primitive/hand/move_joint")
def move_joint(request, context):
    """Set axis positions by name, normalized [0,1] with 1 = closed. Only listed
    axes move; unlisted hold their last target. Rejects (never clamps) empty /
    unknown / duplicate / out-of-range. ok=true means accepted & dispatched, NOT
    reached. Contract: primitive/hand/move_joint."""
    _ = context
    with _lock:
        if _hand is None:
            return _not_ready_response(hand_pb2.MoveJoint_Response,
                                       "hand not initialized")
        new, err = _overlay(_targets, request.targets)
        if err:
            return hand_pb2.MoveJoint_Response(ok=False, message=err)
        try:
            _hand.write_raw([_pos_to_raw(v) for v in new])
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.MoveJoint_Response(ok=False,
                                               message=f"write failed: {exc}")
        _targets[:] = new
    return hand_pb2.MoveJoint_Response(ok=True, message="")


@hand_ctl.grpc("robonix/primitive/hand/set_joint_speed_limits")
def set_joint_speed_limits(request, context):
    """Per-axis speed limit by name, normalized [0,1] with 1 = fastest. Only
    listed axes updated. Contract: primitive/hand/set_joint_speed_limits."""
    _ = context
    with _lock:
        if _hand is None:
            return _not_ready_response(hand_pb2.SetJointSpeedLimits_Response,
                                       "hand not initialized")
        cur = _hand.read_speed_raw()
        if len(cur) != _NUM:
            return hand_pb2.SetJointSpeedLimits_Response(
                ok=False, message="could not read current speed limits")
        new, err = _overlay([_raw_to_lim(v) for v in cur], request.limits)
        if err:
            return hand_pb2.SetJointSpeedLimits_Response(ok=False, message=err)
        try:
            _hand.set_speed_raw([_lim_to_raw(v) for v in new])
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.SetJointSpeedLimits_Response(
                ok=False, message=f"set speed failed: {exc}")
    return hand_pb2.SetJointSpeedLimits_Response(ok=True, message="")


@hand_ctl.grpc("robonix/primitive/hand/set_joint_torque_limits")
def set_joint_torque_limits(request, context):
    """Per-axis torque limit by name, normalized [0,1] with 1 = most. Only
    listed axes updated. Contract: primitive/hand/set_joint_torque_limits."""
    _ = context
    with _lock:
        if _hand is None:
            return _not_ready_response(hand_pb2.SetJointTorqueLimits_Response,
                                       "hand not initialized")
        cur = _hand.read_torque_raw()
        if len(cur) != _NUM:
            return hand_pb2.SetJointTorqueLimits_Response(
                ok=False, message="could not read current torque limits")
        new, err = _overlay([_raw_to_lim(v) for v in cur], request.limits)
        if err:
            return hand_pb2.SetJointTorqueLimits_Response(ok=False, message=err)
        try:
            _hand.set_torque_raw([_lim_to_raw(v) for v in new])
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.SetJointTorqueLimits_Response(
                ok=False, message=f"set torque failed: {exc}")
    return hand_pb2.SetJointTorqueLimits_Response(ok=True, message="")


if __name__ == "__main__":
    hand_ctl.run()
