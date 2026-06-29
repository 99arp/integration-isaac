from __future__ import annotations

from dataclasses import dataclass

from .config import truthy


VALID_LAUNCH_MODES = {"disabled", "manual", "auto_spawn", "auto_retry"}


@dataclass(frozen=True)
class AeroLaunchPolicy:
    launch_mode: str
    require_container: bool
    retry_interval_s: float
    retry_timeout_s: float

    @property
    def should_auto_launch(self) -> bool:
        return self.launch_mode in {"auto_spawn", "auto_retry"}

    @property
    def should_retry(self) -> bool:
        return self.launch_mode == "auto_retry"


def build_launch_policy(aero_config: dict) -> AeroLaunchPolicy:
    enabled = truthy(aero_config.get("enabled", True))
    raw_mode = str(aero_config.get("launch_mode") or "auto_spawn").strip().lower()
    launch_mode = _canonical_launch_mode(raw_mode)
    if not enabled:
        launch_mode = "disabled"

    if launch_mode not in VALID_LAUNCH_MODES:
        modes = ", ".join(sorted(VALID_LAUNCH_MODES))
        raise ValueError(f"unsupported AERO launch_mode {raw_mode!r}; expected one of: {modes}")

    return AeroLaunchPolicy(
        launch_mode=launch_mode,
        require_container=truthy(aero_config.get("require_container", True)),
        retry_interval_s=_float_setting(
            aero_config,
            "retry_interval_s",
            default=2.0,
            minimum=0.1,
        ),
        retry_timeout_s=_float_setting(
            aero_config,
            "retry_timeout_s",
            default=0.0,
            minimum=0.0,
        ),
    )


def _canonical_launch_mode(value: str) -> str:
    aliases = {
        "off": "disabled",
        "false": "disabled",
        "none": "disabled",
        "auto": "auto_spawn",
        "true": "auto_spawn",
        "retry": "auto_retry",
    }
    return aliases.get(value, value)


def _float_setting(
    config: dict,
    name: str,
    *,
    default: float,
    minimum: float,
) -> float:
    try:
        value = float(config.get(name, default))
    except Exception as exc:
        raise ValueError(f"AERO {name} must be a number") from exc
    if value < minimum:
        raise ValueError(f"AERO {name} must be >= {minimum}: {value}")
    return value
