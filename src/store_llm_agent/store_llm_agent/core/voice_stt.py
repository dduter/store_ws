"""호출어(openWakeWord / hello_rokey) + PTT 감지 및 OpenAI whisper-1 STT 모듈."""

from __future__ import annotations

import os
from pathlib import Path
import tempfile
import time
from typing import Any, Callable

from dotenv import load_dotenv
from openai import OpenAI

from store_llm_agent.core.paths import find_workspace_root

SAMPLE_RATE = 16000
FRAME_SIZE = 1280
DEFAULT_MODEL_PATH = find_workspace_root(__file__) / "config" / "voice" / "hello_rokey_8332_32.tflite"
DEFAULT_STT_PROMPT = (
    "포스틱, 아몬드 빼빼로, 토마토주스, 병음료, 담배, 한 갑, 두 갑, 갑, 농심, 롯데, 웅진식품, "
    "3단 진열대, 단맛 낮은 순, 단맛 높은 순, 매대 검수, 유통기한, 폐기통, 결제통"
)


def resolve_input_device() -> int | str | None:
    """환경변수 VOICE_MIC_DEVICE 또는 16kHz 지원 입력 장치를 자동 탐색한다."""
    override = os.environ.get("VOICE_MIC_DEVICE")
    if override:
        return int(override) if override.isdigit() else override

    try:
        import sounddevice as sd

        for idx, dev in enumerate(sd.query_devices()):
            if dev["max_input_channels"] > 0 and int(round(dev["default_samplerate"])) == SAMPLE_RATE:
                return idx
    except Exception:
        pass
    return None


class WakeWordDetector:
    """openWakeWord 기반 호출어 감지기 (corecode/VoiceProcessing 검증 로직 기반)."""

    def __init__(
        self,
        model_path: str | Path = DEFAULT_MODEL_PATH,
        threshold: float = 0.3,
        sample_rate: int = SAMPLE_RATE,
        frame_size: int = FRAME_SIZE,
    ) -> None:
        self.model_path = Path(model_path)
        self.model_name = self.model_path.stem
        self.threshold = threshold
        self.sample_rate = sample_rate
        self.frame_size = frame_size
        self._model: Any = None
        self._stream: Any = None

    def open(self) -> None:
        import openwakeword
        from openwakeword.model import Model
        import sounddevice as sd

        if not self.model_path.exists():
            raise FileNotFoundError(f"호출어 모델 파일을 찾을 수 없습니다: {self.model_path}")

        openwakeword.utils.download_models()
        self._model = Model(wakeword_models=[str(self.model_path)])
        self.resume()

    def pause(self) -> None:
        """녹음 중 ALSA 마이크 중복 점유를 피하기 위해 오디오 스트림만 일시 해제한다."""
        if self._stream is not None:
            self._stream.stop()
            self._stream.close()
            self._stream = None

    def resume(self) -> None:
        """모델 재로드 없이 내부 버퍼를 초기화하고 오디오 입력 스트림을 다시 연다."""
        if self._stream is not None:
            return
        if self._model is not None and hasattr(self._model, "reset"):
            self._model.reset()
        import sounddevice as sd

        self._stream = sd.InputStream(
            samplerate=self.sample_rate,
            channels=1,
            dtype="int16",
            blocksize=self.frame_size,
            device=resolve_input_device(),
        )
        self._stream.start()

    def is_wakeup(self) -> bool:
        if self._model is None:
            raise RuntimeError("WakeWordDetector.open()을 먼저 호출해야 합니다.")
        if self._stream is None:
            time.sleep(0.05)
            return False
        audio_chunk, _ = self._stream.read(self.frame_size)
        prediction = self._model.predict(audio_chunk.flatten())
        confidence = float(prediction.get(self.model_name, 0.0))
        return confidence > self.threshold

    def close(self) -> None:
        self.pause()


class WhisperSTT:
    """마이크 녹음 후 로컬 faster-whisper(무료·VAD) 또는 OpenAI whisper-1으로 음성을 텍스트로 변환한다."""

    def __init__(
        self,
        client: Any | None = None,
        duration_sec: float = 5.0,
        samplerate: int = SAMPLE_RATE,
        env_path: str | Path | None = None,
        language: str = "ko",
        prompt: str | None = DEFAULT_STT_PROMPT,
        backend: str | None = None,
        model_size: str | None = None,
        vad_filter: bool = True,
    ) -> None:
        if env_path is not None:
            load_dotenv(dotenv_path=str(env_path))
        else:
            default_env = find_workspace_root(__file__) / ".env"
            if default_env.exists():
                load_dotenv(dotenv_path=str(default_env))
            else:
                load_dotenv()

        self._client = client
        self.duration_sec = duration_sec
        self.samplerate = samplerate
        self.language = language
        self.prompt = prompt
        self.vad_filter = vad_filter
        self._fw_model: Any = None
        self._resolved_device: str = ""
        self._resolved_compute: str = ""

        env_backend = (backend or os.environ.get("STT_BACKEND") or "openai").strip().lower()
        self.backend = "openai" if client is not None else env_backend
        self.model_size = (model_size or os.environ.get("STT_MODEL") or "").strip()

    @property
    def client(self) -> Any:
        if self._client is None:
            self._client = OpenAI()
        return self._client

    def _resolve_local_spec(self) -> tuple[str, str, str]:
        """GPU 유무에 따라 faster-whisper 모델(GPU: large-v3-turbo, CPU: small)을 자동 선택한다."""
        has_cuda = False
        try:
            import ctranslate2

            has_cuda = ctranslate2.get_cuda_device_count() > 0
        except Exception:
            has_cuda = False

        device = "cuda" if has_cuda else "cpu"
        compute_type = "float16" if has_cuda else "int8"
        model = self.model_size or ("large-v3-turbo" if has_cuda else "small")
        return model, device, compute_type

    @property
    def backend_label(self) -> str:
        if self.backend == "openai":
            return "openai: whisper-1"
        model, device, compute = self._resolve_local_spec()
        vad_tag = ", VAD" if self.vad_filter else ""
        return f"faster-whisper: {model} ({device}/{compute}{vad_tag})"

    def _ensure_local_model(self) -> Any:
        if self._fw_model is None:
            from faster_whisper import WhisperModel

            model, device, compute = self._resolve_local_spec()
            self._resolved_device = device
            self._resolved_compute = compute
            self._fw_model = WhisperModel(model, device=device, compute_type=compute)
        return self._fw_model

    def _transcribe_local(self, wav_path: str | Path) -> str:
        import numpy as np
        import scipy.io.wavfile as wav

        model = self._ensure_local_model()
        sr, data = wav.read(str(wav_path))
        if data.ndim > 1:
            data = data.mean(axis=1)
        if np.issubdtype(data.dtype, np.integer):
            audio_f32 = data.astype(np.float32) / float(np.iinfo(data.dtype).max)
        else:
            audio_f32 = data.astype(np.float32)
        if sr != SAMPLE_RATE and len(audio_f32) > 0:
            # 16kHz가 아닌 파일이 들어온 경우 선형 보간 리샘플링
            target_len = int(round(len(audio_f32) * SAMPLE_RATE / float(sr)))
            audio_f32 = np.interp(
                np.linspace(0.0, len(audio_f32) - 1, target_len, dtype=np.float32),
                np.arange(len(audio_f32), dtype=np.float32),
                audio_f32,
            ).astype(np.float32)

        kwargs: dict[str, Any] = {
            "language": self.language,
            "vad_filter": self.vad_filter,
            "beam_size": 1,
        }
        if self.prompt:
            kwargs["initial_prompt"] = self.prompt
        segments, _info = model.transcribe(audio_f32, **kwargs)
        return " ".join(seg.text.strip() for seg in segments if getattr(seg, "text", "").strip()).strip()

    def _transcribe_openai(self, wav_path: str | Path) -> str:
        kwargs: dict[str, Any] = {
            "model": "whisper-1",
            "language": self.language,
        }
        if self.prompt:
            kwargs["prompt"] = self.prompt
        with open(wav_path, "rb") as f:
            transcript = self.client.audio.transcriptions.create(file=f, **kwargs)
        return str(transcript.text).strip()

    def transcribe_file(self, wav_path: str | Path) -> str:
        """WAV 파일을 로컬 faster-whisper 또는 OpenAI whisper-1으로 변환한다."""
        if self.backend == "openai":
            return self._transcribe_openai(wav_path)
        if self.backend == "local":
            return self._transcribe_local(wav_path)
        try:
            return self._transcribe_local(wav_path)
        except Exception:
            return self._transcribe_openai(wav_path)

    def speech2text(self, on_record_done: Callable[[float], None] | None = None) -> str:
        """마이크에서 duration_sec 동안 녹음 후 whisper-1으로 텍스트 변환한다."""
        import scipy.io.wavfile as wav
        import sounddevice as sd

        t0 = time.perf_counter()
        audio = sd.rec(
            int(self.duration_sec * self.samplerate),
            samplerate=self.samplerate,
            channels=1,
            dtype="int16",
            device=resolve_input_device(),
        )
        sd.wait()
        rec_elapsed = time.perf_counter() - t0
        if on_record_done is not None:
            on_record_done(rec_elapsed)

        tmp_path: str | None = None
        try:
            with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as temp_wav:
                tmp_path = temp_wav.name
            wav.write(tmp_path, self.samplerate, audio)
            return self.transcribe_file(tmp_path)
        finally:
            if tmp_path and os.path.exists(tmp_path):
                os.remove(tmp_path)
