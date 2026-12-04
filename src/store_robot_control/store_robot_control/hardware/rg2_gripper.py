from inspect import signature
from math import isfinite
from time import monotonic, sleep


class GripperSafetyLatchError(RuntimeError):
    """RG2 안전 스위치(safety_error / s1_trigged / s2_trigged) 래치 감지 예외."""


class RG2Gripper:
    UNIT_ID = 65
    WIDTH_REGISTER = 267
    STATUS_REGISTER = 268
    MOVE_COMMAND = 16
    SAFETY_LATCH_MASK = 64 | 32 | 8  # safety_error(64) | s2_trigged(32) | s1_trigged(8)
    LIMITS = {"rg2": (110.0, 40.0), "rg6": (160.0, 120.0)}

    def __init__(self, ip, port, gripper_type="rg2", wait_after_move_sec=0.6, dry_run=False):
        self._max_width, self._max_force = self.LIMITS[gripper_type.lower()]
        if not isfinite(wait_after_move_sec) or wait_after_move_sec < 0:
            raise ValueError("그리퍼 대기 시간은 유한한 0 이상의 수여야 합니다.")
        self._ip, self._port = ip, port
        self._delay = wait_after_move_sec
        self._dry_run = dry_run
        self._client = None
        self._width_mm = self._max_width
        self._force_n = 0.0
        self._closing = False
        self._last_status_raw = 0
        self._known_open_width_mm: float | None = None
        self.simulate_grip_fail = False

    def connect(self):
        if self._dry_run or self._client is not None:
            return True

        from pymodbus.client import ModbusTcpClient

        client = ModbusTcpClient(self._ip, port=self._port, timeout=1.0)
        try:
            if not client.connect():
                raise ConnectionError("그리퍼 Modbus 연결에 실패했습니다.")
        except Exception:
            client.close()
            raise
        self._client = client
        return True

    def close(self):
        if self._client is not None:
            client, self._client = self._client, None
            client.close()

    def _request(self, method_name, **kwargs):
        if self._client is None:
            raise ConnectionError("그리퍼 Modbus 연결이 필요합니다.")
        method = getattr(self._client, method_name)
        unit_key = "device_id" if "device_id" in signature(method).parameters else "slave"
        last_error = None
        for attempt in range(3):
            try:
                response = method(**kwargs, **{unit_key: self.UNIT_ID})
            except Exception as exc:
                last_error = exc
            else:
                if response is not None and not response.isError():
                    return response
                last_error = response
            if attempt < 2:
                sleep(0.05)
        raise ConnectionError(f"그리퍼 Modbus 요청 실패 ({method_name}): {last_error}")

    def _read_register(self, address):
        return self._request("read_holding_registers", address=address, count=1).registers[0]

    def _move(self, width_mm, force_n, *, closing):
        if not isfinite(width_mm) or not 0 <= width_mm <= self._max_width:
            raise ValueError("그리퍼 폭이 허용 범위를 벗어났습니다.")
        if not isfinite(force_n) or not 3 <= force_n <= self._max_force:
            raise ValueError("그리퍼 힘이 허용 범위를 벗어났습니다.")
        width_reg = round(width_mm * 10)
        force_reg = round(force_n * 10)
        if self._dry_run:
            self._width_mm = width_reg / 10.0
            self._force_n = force_reg / 10.0
            self._closing = closing
            return
        target_w = width_reg / 10.0
        if (
            not closing
            and self._known_open_width_mm is not None
            and abs(target_w - self._known_open_width_mm) <= 2.0
        ):
            status = self._read_register(self.STATUS_REGISTER)
            self._last_status_raw = status
            if status & self.SAFETY_LATCH_MASK:
                self._known_open_width_mm = None
                raise GripperSafetyLatchError(
                    f"RG2 안전 스위치가 잠겨 있습니다(status=0x{status:04x}). 툴 전원 또는 192.168.1.1에서 해제하세요."
                )
            if not (status & 1):
                return
        self._known_open_width_mm = None
        self._request("write_registers", address=0, values=[force_reg, width_reg, self.MOVE_COMMAND])
        sleep(self._delay)
        if not self.wait_until_idle():
            raise TimeoutError("그리퍼가 제한 시간 내에 정지하지 않았습니다.")
        if not closing:
            self._known_open_width_mm = target_w

    def move_mm(self, width_mm, force_n):
        self._move(width_mm, force_n, closing=True)

    def open_mm(self, open_width_mm, force_n):
        self._move(open_width_mm, force_n, closing=False)

    def get_width_mm(self) -> float:
        if self._dry_run:
            return self._width_mm
        return self._read_register(self.WIDTH_REGISTER) / 10.0

    def get_status_bits(self) -> dict:
        if self._dry_run:
            status = 2 if self._closing and not self.simulate_grip_fail else 0
        else:
            status = self._read_register(self.STATUS_REGISTER)
        self._last_status_raw = status
        return {"busy": bool(status & 1), "grip_detected": bool(status & 2)}

    def verify_ready(self) -> None:
        if self._dry_run:
            return
        status = self._read_register(self.STATUS_REGISTER)
        self._last_status_raw = status
        if status & self.SAFETY_LATCH_MASK:
            self._known_open_width_mm = None
            raise GripperSafetyLatchError(
                f"RG2 안전 스위치가 잠겨 있습니다(status=0x{status:04x}). 툴 전원 또는 192.168.1.1에서 해제하세요."
            )

    def is_grip_detected(self) -> bool:
        return self.get_status_bits()["grip_detected"]

    def wait_until_idle(self, timeout_sec=5.0) -> bool:
        deadline = monotonic() + timeout_sec
        while True:
            bits = self.get_status_bits()
            if not self._dry_run and (self._last_status_raw & self.SAFETY_LATCH_MASK):
                self._known_open_width_mm = None
                raise GripperSafetyLatchError(
                    f"RG2 안전 스위치가 잠겨 있습니다(status=0x{self._last_status_raw:04x}). "
                    "툴 전원 또는 192.168.1.1에서 해제하세요."
                )
            if not bits["busy"]:
                return True
            remaining = deadline - monotonic()
            if remaining <= 0:
                return False
            sleep(min(0.05, remaining))
