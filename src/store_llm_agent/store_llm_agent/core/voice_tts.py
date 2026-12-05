"""음성 안내(TTS) 출력 모듈.

합성 우선순위: Edge 신경망 음성(기본) → gTTS 폴백.
OpenAI TTS는 프로젝트 권한이 있을 때만 `TTS_BACKEND=openai`로 선택해 사용한다.
"""

from __future__ import annotations

import asyncio
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import threading
from typing import Any

from dotenv import load_dotenv
from openai import OpenAI

DEFAULT_EDGE_VOICE = "ko-KR-SunHiNeural"
DEFAULT_SPEED = 1.05

# 한국어 Edge 음성: ko-KR-SunHiNeural(여), ko-KR-InJoonNeural(남), ko-KR-HyunsuMultilingualNeural(남)
_PAREN_CONTENT = re.compile(r"\([^()]*\)|（[^（）]*）|\[[^\[\]]*\]|\{[^{}]*\}|【[^【】]*】|〔[^〔〕]*〕")
_SYMBOLS_TO_SPACE = re.compile(r"->|=>|[_→←↑↓➔➜⇒⇐▶◀•·*#`|\\/<>\[\]{}^=~\"“”]")


def clean_text(text: str) -> str:
    """TTS가 괄호 안 설명이나 기호를 읽지 않도록 괄호 내용과 특수문자를 제거한다."""
    cleaned = text or ""
    while True:
        stripped = _PAREN_CONTENT.sub(" ", cleaned)
        if stripped == cleaned:
            break
        cleaned = stripped
    cleaned = _SYMBOLS_TO_SPACE.sub(" ", cleaned)
    return re.sub(r"\s+", " ", cleaned).strip()


class SpeechTTS:
    """텍스트 대사를 합성해 스피커로 재생한다."""

    def __init__(
        self,
        client: Any | None = None,
        model: str = "tts-1",
        voice: str = "nova",
        env_path: str | Path | None = None,
        edge_voice: str | None = None,
        speed: float = DEFAULT_SPEED,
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
        self.edge_voice = edge_voice or os.environ.get("TTS_VOICE") or DEFAULT_EDGE_VOICE
        self.speed = speed
        self._lock = threading.Lock()

    @property
    def client(self) -> Any:
        if self._client is None:
            self._client = OpenAI()
        return self._client

    def synthesize_to_file(self, text: str, out_path: str | Path) -> Path:
        """OpenAI TTS로 텍스트를 WAV 파일로 합성해 저장한다. (OpenAI TTS 권한 필요)"""
        cleaned = clean_text(text)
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

    def _synthesize_edge(self, text: str, out_path: str) -> None:
        import edge_tts

        asyncio.run(edge_tts.Communicate(text, self.edge_voice).save(out_path))

    @staticmethod
    def _synthesize_gtts(text: str, out_path: str) -> None:
        from gtts import gTTS

        gTTS(text=text, lang="ko").save(out_path)

    def speak(self, text: str) -> bool:
        """기호를 제거한 텍스트를 합성해 스피커로 동기 재생한다."""
        cleaned = clean_text(text)
        if not cleaned:
            return False

        paths: list[str] = []

        def _tmp(suffix: str) -> str:
            with tempfile.NamedTemporaryFile(suffix=suffix, delete=False) as tmp:
                paths.append(tmp.name)
                return tmp.name

        try:
            if os.environ.get("TTS_BACKEND", "").lower() == "openai":
                try:
                    wav = _tmp(".wav")
                    self.synthesize_to_file(cleaned, wav)
                    self._play_audio(wav, self.speed)
                    return True
                except Exception:
                    pass
            try:
                mp3 = _tmp(".mp3")
                self._synthesize_edge(cleaned, mp3)
                self._play_audio(mp3, self.speed)
                return True
            except Exception:
                mp3 = _tmp(".mp3")
                self._synthesize_gtts(cleaned, mp3)
                self._play_audio(mp3, self.speed)
                return True
        finally:
            for p in paths:
                if os.path.exists(p):
                    os.remove(p)

    def speak_async(self, text: str) -> None:
        """ROS 2 콜백을 블로킹하지 않도록 백그라운드 스레드에서 순차 재생한다."""
        if not clean_text(text):
            return

        def _worker() -> None:
            with self._lock:
                try:
                    self.speak(text)
                except Exception as exc:
                    print(f"[SpeechTTS] 음성 재생 실패: {exc}", file=sys.stderr, flush=True)

        # 노드 종료 직전 발화도 끊기지 않도록 non-daemon 스레드로 짧게 마무리한다.
        threading.Thread(target=_worker, daemon=False).start()

    @staticmethod
    def _play_audio(audio_path: str | Path, speed: float = 1.0) -> None:
        """PipeWire/Pulse 환경 호환 ffplay → gst-play-1.0 → pw-play → sounddevice → paplay/aplay 순으로 재생한다."""
        path_str = str(audio_path)
        env = os.environ.copy()
        env.setdefault("SDL_VIDEODRIVER", "dummy")
        for driver in ("pulseaudio", "pipewire", ""):
            run_env = env.copy()
            if driver:
                run_env["SDL_AUDIODRIVER"] = driver
            try:
                subprocess.run(
                    [
                        "ffplay", "-nodisp", "-autoexit", "-loglevel", "error",
                        "-af", f"atempo={speed}", path_str,
                    ],
                    check=True, env=run_env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                )
                return
            except Exception:
                continue

        for cmd in (
            ["gst-play-1.0", "--no-interactive", "--quiet", path_str],
            ["pw-play", path_str],
        ):
            try:
                subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return
            except Exception:
                continue

        if path_str.endswith(".wav"):
            try:
                import sounddevice as sd
                import scipy.io.wavfile as wav

                samplerate, data = wav.read(path_str)
                sd.play(data, int(samplerate * speed))
                sd.wait()
                return
            except Exception:
                pass

        for cmd in (["paplay", path_str], ["aplay", path_str]):
            try:
                subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return
            except Exception:
                continue
        raise RuntimeError("사용 가능한 오디오 출력 장치(ffplay/sounddevice/paplay/aplay)를 찾지 못했습니다.")
