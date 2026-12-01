"""VoiceSTT / WakeWordDetector 단위 테스트 (오프라인 Mock)."""

from pathlib import Path
from types import SimpleNamespace

import pytest

from store_llm_agent.core.voice_stt import WakeWordDetector, WhisperSTT


def test_whisper_stt_transcribe_file(tmp_path: Path) -> None:
    dummy_wav = tmp_path / "sample.wav"
    dummy_wav.write_bytes(b"RIFF0000WAVEfmt ")

    mock_client = SimpleNamespace(
        audio=SimpleNamespace(
            transcriptions=SimpleNamespace(
                create=lambda **_kwargs: SimpleNamespace(text="  포스틱 하나 줘  ")
            )
        )
    )
    stt = WhisperSTT(client=mock_client)
    assert stt.transcribe_file(dummy_wav) == "포스틱 하나 줘"


def test_whisper_stt_transcribe_file_local_faster_whisper(tmp_path: Path) -> None:
    import numpy as np
    import scipy.io.wavfile as wav

    dummy_wav = tmp_path / "local.wav"
    wav.write(str(dummy_wav), 16000, np.zeros(1600, dtype=np.int16))

    captured: dict = {}

    class _FakeLocalModel:
        def transcribe(self, audio, **kwargs):
            captured["audio"] = audio
            captured["kwargs"] = kwargs
            return [SimpleNamespace(text=" 포스틱 "), SimpleNamespace(text=" 하나 줘 ")], SimpleNamespace()

    stt = WhisperSTT(backend="local")
    stt._fw_model = _FakeLocalModel()
    assert stt.transcribe_file(dummy_wav) == "포스틱 하나 줘"
    assert isinstance(captured["audio"], np.ndarray)
    assert captured["kwargs"]["language"] == "ko"
    assert captured["kwargs"]["vad_filter"] is True
    assert "포스틱" in captured["kwargs"]["initial_prompt"]


def test_wakeword_detector_requires_open() -> None:
    detector = WakeWordDetector(model_path="/nonexistent/model.tflite")
    with pytest.raises(RuntimeError):
        detector.is_wakeup()


def test_wakeword_detector_resume_resets_model_buffer(monkeypatch) -> None:
    import sys

    detector = WakeWordDetector(model_path="/nonexistent/model.tflite")
    reset_calls = 0

    class _FakeModel:
        def reset(self) -> None:
            nonlocal reset_calls
            reset_calls += 1

    class _FakeStream:
        def start(self) -> None:
            pass

    detector._model = _FakeModel()
    monkeypatch.setitem(sys.modules, "sounddevice", SimpleNamespace(InputStream=lambda **_kw: _FakeStream()))
    monkeypatch.setattr("store_llm_agent.core.voice_stt.resolve_input_device", lambda: None)

    detector.resume()
    assert reset_calls == 1
