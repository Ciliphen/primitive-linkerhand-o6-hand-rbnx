# Public deploy config for robonix.primitive.linkerhand.o6.hand.
# Values below are the ones this deploy uses; the type/unit/constraint note
# above each key is the contract.
config:
  # string, required. Path to the vendored LinkerHand SDK checkout (the repo's
  # git submodule at third_party/linkerhand-python-sdk). The SDK is imported
  # from here, not pip-installed — no PyPI package exists for it.
  sdk_path: /root/workspace/third_party/linkerhand-python-sdk

  # string, default: right; accepted values: right, left.
  # Selects the hand's Modbus slave id (0x27 right / 0x28 left). A wrong value
  # means the hand never answers and CMD_INIT fails on the version readback.
  hand_type: right

  # string, default: O6. Hand model the SDK loads (selects the joint table).
  hand_joint: O6

  # string, required for this deployment. Serial port of the USB-RS485 adapter.
  # The O6 on this robot is wired Modbus RTU, not CAN; leaving this empty makes
  # the SDK try CAN instead.
  modbus_port: /dev/ttyUSB0

  # string, default: can0. Only used if modbus_port is empty (CAN variant).
  can_channel: can0

  # integer list, length 6, firmware units 0..255 — NOT the [0,1] contract
  # units. Applied once at init via the SDK's set_speed; there is no speed rpc
  # at init time. To change speed limits at runtime use the
  # robonix/primitive/hand/set_joint_speed_limits contract (which takes [0,1]).
  speed: [120, 250, 250, 250, 250, 250]

  # integer list, length 6, firmware units 0..255. As above: init-time torque
  # ceilings, runtime changes go through set_joint_torque_limits.
  torque: [200, 200, 200, 200, 200, 200]

  # float, seconds, default: 30.0; must be > 0.
  # How long the provider waits for the first state readback before declaring
  # the hand unreachable and failing CMD_INIT.
  sentinel_timeout_s: 30.0
