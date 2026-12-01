"""OpenAI TTS(tts-1) 기반 음성 안내 출력 모듈."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import tempfile
import threading
from typing import Any

from dotenv import load_dotenv
from openai import OpenAI


class SpeechTTS:
    """텍스트 대사를 OpenAI TTS로 합성해 스피커로 재생한다."""

    def __init__(
        self,
        client: Any | None = None,
        model: str = "tts-1",
        voice: str = "nova",
        env_path: str | Path | None = None,
    ) -> None:
        if env_path is not None:
            load_dotenv(dotenv_path=str(env_path))
        else:
            default_env = Path(__file__).resolve().parents[4] / ".env"
            if default_env.exists():
                load_dotenv(dotenv_path=str(default_env))
            else:
                load_dotenv()

        self._client = client
        self.model = model
        self.voice = voice
        self._lock = threading.Lock()

    @property
    def client(self) -> Any:
        if self._client is None:
            self._client = OpenAI()
        return self._client

    def synthesize_to_file(self, text: str, out_path: str | Path) -> Path:
        """텍스트를 WAV 파일로 합성해 저장한다."""
        cleaned = (text or "").strip()
        if not cleaned:
            raise ValueError("TTS로 변환할 텍스트가 비어 있습니다.")

        target = Path(out_path)
        response = self.client.audio.speech.create(
            model=self.model,
            voice=self.voice,
            input=cleaned,
            response_format="wav",
        )
        response.stream_to_file(str(target))
        return target

    def speak(self, text: str) -> bool:
        """텍스트를 합성해 시스템 스피커로 동기 재생한다. OpenAI tts-1 실패 시 gTTS로 폴백한다."""
        cleaned = (text or "").strip()
        if not cleaned:
            return False

        tmp_wav: str | None = None
        tmp_mp3: str | None = None
        try:
            try:
                with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as tmp:
                    tmp_wav = tmp.name
                self.synthesize_to_file(cleaned, tmp_wav)
                self._play_audio(tmp_wav)
                return True
            except Exception:
                from gtts import gTTS

                with tempfile.NamedTemporaryFile(suffix=".mp3", delete=False) as tmp:
                    tmp_mp3 = tmp.name
                gTTS(text=cleaned, lang="ko").save(tmp_mp3)
                self._play_audio(tmp_mp3)
                return True
        finally:
            for p in (tmp_wav, tmp_mp3):
                if p and os.path.exists(p):
                    os.remove(p)

    def speak_async(self, text: str) -> None:
        """ROS 2 콜백을 블로킹하지 않도록 백그라운드 스레드에서 순차 재생한다."""
        cleaned = (text or "").strip()
        if not cleaned:
            return

        def _worker() -> None:
            with self._lock:
                try:
                    self.speak(cleaned)
                except Exception:
                    pass

        threading.Thread(target=_worker, daemon=True).start()

    @staticmethod
    def _play_audio(audio_path: str | Path) -> None:
        """WAV/MP3 파일을 ffplay, sounddevice, paplay, aplay 순으로 재생한다."""
        path_str = str(audio_path)
        if path_str.endswith(".wav"):
            try:
                import sounddevice as sd
                import scipy.io.wavfile as wav

                samplerate, data = wav.read(path_str)
                sd.play(data, samplerate)
                sd.wait()
                return
            except Exception:
                pass

        for cmd in (
            ["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", path_str],
            ["paplay", path_str],
            ["aplay", path_str],
        ):
            try:
                subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return
            except Exception:
                continue
        raise RuntimeError("사용 가능한 오디오 출력 장치(ffplay/sounddevice/paplay/aplay)를 찾지 못했습니다.")
