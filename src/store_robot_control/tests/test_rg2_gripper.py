from types import SimpleNamespace

import pytest

from store_robot_control.hardware.rg2_gripper import GripperSafetyLatchError, RG2Gripper


def test_dry_run_open_grasp_and_grip_failure():
    gripper = RG2Gripper("unused", 502, dry_run=True)
    assert gripper.connect()
    assert gripper.get_width_mm() == 110.0
    gripper.open_mm(84.13, 20.04)
    assert gripper.get_width_mm() == 84.1
    assert gripper.get_status_bits() == {"busy": False, "grip_detected": False}
    gripper.move_mm(42.56, 17.26)
    assert gripper.get_width_mm() == 42.6
    assert gripper._force_n == 17.3
    assert gripper.is_grip_detected()
    gripper.simulate_grip_fail = True
    gripper.move_mm(40, 15)
    assert not gripper.is_grip_detected()
    assert gripper.wait_until_idle()
    gripper.close()


@pytest.mark.parametrize("unit_key", ["slave", "device_id"])
def test_modbus_register_conversion(unit_key):
    writes, reads = [], []

    def write(address, values, *, slave=None, device_id=None):
        writes.append((address, values, slave, device_id))
        return SimpleNamespace(isError=lambda: False)

    def read(address, count, *, slave=None, device_id=None):
        reads.append((address, count, slave, device_id))
        return SimpleNamespace(isError=lambda: False, registers=[426 if address == 267 else 2])

    if unit_key == "slave":
        def write_registers(address, values, *, slave):
            return write(address, values, slave=slave)

        def read_holding_registers(address, count, *, slave):
            return read(address, count, slave=slave)
    else:
        def write_registers(address, values, *, device_id):
            return write(address, values, device_id=device_id)

        def read_holding_registers(address, count, *, device_id):
            return read(address, count, device_id=device_id)

    gripper = RG2Gripper("unused", 502, wait_after_move_sec=0)
    gripper._client = SimpleNamespace(
        write_registers=write_registers, read_holding_registers=read_holding_registers,
    )
    gripper.move_mm(42.56, 17.26)
    assert gripper.get_width_mm() == 42.6
    assert gripper.get_status_bits() == {"busy": False, "grip_detected": True}
    unit = (65, None) if unit_key == "slave" else (None, 65)
    assert writes == [(0, [173, 426, 16], *unit)]
    assert reads == [(268, 1, *unit), (267, 1, *unit), (268, 1, *unit)]


def test_safety_latch_detected_and_redundant_open_skipped():
    writes, status_val = [], [0]

    def write_registers(address, values, *, slave=None, device_id=None):
        writes.append((address, values))
        return SimpleNamespace(isError=lambda: False)

    def read_holding_registers(address, count, *, slave=None, device_id=None):
        return SimpleNamespace(isError=lambda: False, registers=[800 if address == 267 else status_val[0]])

    gripper = RG2Gripper("unused", 502, wait_after_move_sec=0)
    gripper._client = SimpleNamespace(
        write_registers=write_registers, read_holding_registers=read_holding_registers,
    )
    gripper.verify_ready()
    gripper.open_mm(80.0, 30.0)
    assert len(writes) == 1
    # 이미 80mm(±2mm)로 열린 상태면 중복 Modbus 쓰기를 생략하고 상태만 확인한다.
    gripper.open_mm(80.5, 30.0)
    assert len(writes) == 1

    # 안전 스위치(safety_error=64)가 래치되면 동작 전 즉시 차단한다.
    status_val[0] = 64
    with pytest.raises(GripperSafetyLatchError):
        gripper.verify_ready()


def test_modbus_transient_error_retries_and_succeeds():
    attempts = {"count": 0}

    def read_holding_registers(address, count, *, device_id):
        attempts["count"] += 1
        if attempts["count"] == 1:
            return SimpleNamespace(isError=lambda: True)
        if attempts["count"] == 2:
            raise OSError("transient 0-byte read")
        return SimpleNamespace(isError=lambda: False, registers=[512])

    gripper = RG2Gripper("unused", 502, wait_after_move_sec=0)
    gripper._client = SimpleNamespace(read_holding_registers=read_holding_registers)

    assert gripper.get_width_mm() == 51.2
    assert attempts["count"] == 3


def test_modbus_persistent_error_raises_connection_error():
    attempts = {"count": 0}

    def read_holding_registers(address, count, *, device_id):
        attempts["count"] += 1
        return SimpleNamespace(isError=lambda: True)

    gripper = RG2Gripper("unused", 502, wait_after_move_sec=0)
    gripper._client = SimpleNamespace(read_holding_registers=read_holding_registers)

    with pytest.raises(ConnectionError, match="그리퍼 Modbus 요청 실패"):
        gripper.get_width_mm()
    assert attempts["count"] == 3
