"""마이크 호출어/PTT 감지 후 OpenAI whisper-1 STT 결과를 발행하는 ROS 2 노드."""

from __future__ import annotations

import json
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

from store_interfaces.msg import NodeHealth
from store_llm_agent.core.voice_stt import DEFAULT_MODEL_PATH, WakeWordDetector, WhisperSTT


_WHISPER_SILENCE_HALLUCINATIONS = (
    "시청해 주셔서 감사합니다",
    "시청해주셔서 감사합니다",
    "구독과 좋아요",
    "알림 설정",
    "자막 제공",
    "mbc 뉴스",
    "kbs 뉴스",
    "sbs 뉴스",
    "뉴스 김",
    "감사합니다.",
    "고맙습니다.",
)


def _is_whisper_hallucination(text: str) -> bool:
    norm = (text or "").strip().lower()
    if not norm:
        return True
    if norm in ("감사합니다.", "감사합니다", "고맙습니다.", "고맙습니다", "네.", "음"):
        return True
    return any(phrase in norm for phrase in _WHISPER_SILENCE_HALLUCINATIONS[:-2])


class VoiceNode(Node):
    """호출어(openWakeWord) 및 PTT 트리거 기반 음성 인식 노드."""

    def __init__(self) -> None:
        super().__init__("voice_node")
        self.declare_parameter("model_path", str(DEFAULT_MODEL_PATH))
        self.declare_parameter("wakeword_threshold", 0.3)
        self.declare_parameter("record_duration_sec", 5.0)
        self.declare_parameter("enable_wakeword", True)

        model_path = self.get_parameter("model_path").get_parameter_value().string_value
        threshold = self.get_parameter("wakeword_threshold").get_parameter_value().double_value
        duration = self.get_parameter("record_duration_sec").get_parameter_value().double_value
        self._enable_wakeword = self.get_parameter("enable_wakeword").get_parameter_value().bool_value

        self._stt = WhisperSTT(duration_sec=duration)
        self._detector = WakeWordDetector(model_path=model_path, threshold=threshold)
        self._lock = threading.Lock()
        self._ptt_event = threading.Event()
        self._wakeword_active = False
        self._thread: threading.Thread | None = None
        self._running = True
        self._health_state = "OK"
        self._health_msg = "voice_node ready"

        self._pub_transcript = self.create_publisher(String, "/store/voice/transcript", 10)
        self._pub_state = self.create_publisher(String, "/store/voice/state", 10)
        self._pub_health = self.create_publisher(NodeHealth, "/store/node_health", 10)
        self._state_seq = 0
        self.create_subscription(Bool, "/store/voice/ptt_trigger", self._on_ptt, 10)
        self.create_timer(2.0, self._publish_health)
        self._publish_voice_state("idle")

        if self._enable_wakeword:
            self._thread = threading.Thread(target=self._wakeword_loop, daemon=True)
            self._thread.start()

    def _publish_health(self) -> None:
        msg = NodeHealth()
        msg.node_name = "voice_node"
        msg.alive = True
        msg.state = self._health_state
        msg.message = self._health_msg
        msg.stamp = self.get_clock().now().to_msg()
        self._pub_health.publish(msg)

    def _publish_transcript(self, text: str, source: str) -> None:
        cleaned = (text or "").strip()
        if not cleaned:
            return
        payload = json.dumps({"text": cleaned, "source": source}, ensure_ascii=False)
        msg = String()
        msg.data = payload
        self._pub_transcript.publish(msg)
        self.get_logger().info(f"음성 발행({source}): {cleaned}")

    def _publish_voice_state(
        self,
        state: str,
        *,
        source: str = "",
        text: str = "",
        duration_sec: float = 0.0,
        message: str = "",
    ) -> int:
        self._state_seq += 1
        seq = self._state_seq
        payload = json.dumps(
            {
                "state": state,
                "source": source,
                "text": text,
                "duration_sec": float(duration_sec),
                "message": message,
            },
            ensure_ascii=False,
        )
        msg = String()
        msg.data = payload
        self._pub_state.publish(msg)
        return seq

    def _schedule_idle(self, seq: int, delay_sec: float) -> None:
        def _reset() -> None:
            time.sleep(delay_sec)
            if self._running and self._state_seq == seq:
                self._publish_voice_state("idle")

        threading.Thread(target=_reset, daemon=True).start()

    def _on_ptt(self, msg: Bool) -> None:
        if not msg.data:
            return
        if self._wakeword_active:
            # PortAudio 스트림은 단일 스레드(_wakeword_loop)에서만 열고 닫아야 SIGSEGV(-11)를 방지할 수 있다.
            self._ptt_event.set()
            return
        threading.Thread(target=self._capture_and_publish, args=("ptt",), daemon=True).start()

    def _capture_and_publish(self, source: str) -> None:
        if not self._lock.acquire(blocking=False):
            return
        paused = False
        try:
            if hasattr(self._detector, "pause"):
                self._detector.pause()
                paused = True
            self.get_logger().info(f"{self._stt.duration_sec:.0f}초 동안 말씀하세요...")
            self._publish_voice_state(
                "listening", source=source, duration_sec=float(self._stt.duration_sec),
            )
            text = self._stt.speech2text(
                on_record_done=lambda _sec: self._publish_voice_state("transcribing", source=source)
            )
            cleaned = (text or "").strip()
            if cleaned and not _is_whisper_hallucination(cleaned):
                # 인식 직후 processing 상태를 먼저 표시해 오케스트레이터 실행 중 UI가 처리중을 유지하게 한다.
                self._publish_voice_state("processing", source=source, text=cleaned)
                self._publish_transcript(cleaned, source=source)
            else:
                if cleaned:
                    self.get_logger().info(f"무음 환각 문구 무시({source}): {cleaned}")
                seq = self._publish_voice_state("empty", source=source)
                self._schedule_idle(seq, 1.8)
        except Exception as exc:
            self.get_logger().error(f"STT 처리 오류: {exc}")
            seq = self._publish_voice_state("error", source=source, message=str(exc))
            self._schedule_idle(seq, 2.4)
        finally:
            if paused and self._running and self._enable_wakeword and hasattr(self._detector, "resume"):
                try:
                    self._detector.resume()
                except Exception as exc:
                    self.get_logger().error(f"WakeWord 재개 오류: {exc}")
            self._lock.release()

    def _wakeword_loop(self) -> None:
        try:
            self._detector.open()
            self._wakeword_active = True
            self.get_logger().info("호출어 감지기 시작됨 (hello_rokey)")
        except Exception as exc:
            self._wakeword_active = False
            self._health_state = "WARN"
            self._health_msg = f"WakeWord 비활성(PTT 전용): {exc}"
            self.get_logger().warn(self._health_msg)
            return

        try:
            while self._running and rclpy.ok():
                if self._ptt_event.is_set():
                    self._ptt_event.clear()
                    self.get_logger().info("PTT 버튼 감지 → 음성 녹음 시작")
                    self._capture_and_publish("ptt")
                    continue
                if self._detector.is_wakeup():
                    self.get_logger().info("호출어 감지 → 음성 녹음 시작")
                    self._capture_and_publish("wakeword")
                    time.sleep(1.0)
        except Exception as exc:
            self._health_state = "ERROR"
            self._health_msg = f"WakeWord 루프 중단: {exc}"
            self.get_logger().error(self._health_msg)
        finally:
            self._wakeword_active = False
            self._detector.close()

    def destroy_node(self) -> bool:
        self._running = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._detector.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VoiceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
