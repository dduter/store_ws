"""SpeechTTS 단위 테스트 (오프라인 Mock)."""

from pathlib import Path
from types import SimpleNamespace

import pytest

from store_llm_agent.core.voice_tts import SpeechTTS, clean_text


def test_clean_text_removes_symbols_underscores_and_arrows() -> None:
    raw = "pepero_almond → 결제통 -> 이동 ⇒ 완료 (재고=3) *주의*"
    cleaned = clean_text(raw)
    for symbol in ("_", "→", "->", "⇒", "=", "*"):
        assert symbol not in cleaned
    assert cleaned == "pepero almond 결제통 이동 완료 주의"
    assert clean_text("토마토주스 이동 완료 (tier_2_0, 12초) [참고] （괄호 (중첩) 포함）") == "토마토주스 이동 완료"
    assert clean_text("  ") == ""


def test_speech_tts_synthesize_to_file(tmp_path: Path) -> None:
    def _mock_create(**_kwargs):
        return SimpleNamespace(
            stream_to_file=lambda p: Path(p).write_bytes(b"RIFF0000WAVEfmt ")
        )

    mock_client = SimpleNamespace(
        audio=SimpleNamespace(speech=SimpleNamespace(create=_mock_create))
    )
    tts = SpeechTTS(client=mock_client)
    out = tts.synthesize_to_file("아몬드 빼빼로 1개를 결제통으로 옮겼습니다.", tmp_path / "out.wav")
    assert out.exists()
    assert out.read_bytes().startswith(b"RIFF")


def test_speech_tts_empty_raises(tmp_path: Path) -> None:
    tts = SpeechTTS(client=SimpleNamespace())
    with pytest.raises(ValueError):
        tts.synthesize_to_file("   ", tmp_path / "empty.wav")
