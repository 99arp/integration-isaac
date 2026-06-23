from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any, Dict, Optional

CACHE_VERSION = 5


def _stable_json(payload: Any) -> str:
    return json.dumps(
        payload,
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=True,
        default=str,
    )


def compute_scene_cache_key(
    terrain_config: Optional[Dict[str, Any]],
    forest_config: Optional[Dict[str, Any]],
) -> str:
    payload = {
        "version": CACHE_VERSION,
        "terrain_config": terrain_config or {},
        "forest_config": forest_config or {},
    }
    data = _stable_json(payload)
    return hashlib.sha256(data.encode("utf-8")).hexdigest()


def resolve_cache_dir(base_dir: Path, override: Optional[str]) -> Path:
    if override:
        path = Path(override)
        if not path.is_absolute():
            path = (base_dir / path).resolve()
        return path
    return (base_dir / "cache" / "scene").resolve()


class SceneCache:
    def __init__(self, cache_dir: Path, key: str, enabled: bool = True):
        self._cache_dir = Path(cache_dir)
        self._key = key
        self._enabled = bool(enabled)

    @property
    def cache_dir(self) -> Path:
        return self._cache_dir

    @property
    def enabled(self) -> bool:
        return self._enabled

    @property
    def usd_path(self) -> Path:
        return self._cache_dir / f"scene_{self._key}.usd"

    def exists(self) -> bool:
        return self._enabled and self.usd_path.exists()

    def ensure_dir(self) -> None:
        if not self._enabled:
            return
        self._cache_dir.mkdir(parents=True, exist_ok=True)

    def clear(self) -> int:
        path = self.usd_path
        if path.exists():
            try:
                path.unlink()
                return 1
            except Exception:
                return 0
        return 0

    def clear_all(self) -> int:
        if not self._cache_dir.exists():
            return 0
        removed = 0
        for path in self._cache_dir.glob("scene_*.usd"):
            try:
                path.unlink()
                removed += 1
            except Exception:
                pass
        return removed
