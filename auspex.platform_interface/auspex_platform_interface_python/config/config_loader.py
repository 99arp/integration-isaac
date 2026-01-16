from pathlib import Path
from typing import Any, Dict
import carb
import yaml
import _jsonnet

class ConfigLoader:
    """Loads Jsonnet config  into a dict """

    def __init__(
        self,
        config_path: str = "config.jsonnet",
    ):

        # Resolve relative paths against this extension's config folder (not the process CWD).
        candidate = Path(config_path)
        resolved_path = (
            candidate
            if candidate.is_absolute()
            else (Path(__file__).resolve().parent / candidate).resolve()
        )

        if not resolved_path.exists():
            raise RuntimeError(
                f"Opening input file: {resolved_path} (from {config_path}): No such file or directory"
            )

        self._config_path = str(resolved_path)
        json_str = _jsonnet.evaluate_file(self._config_path)
        self._config = yaml.safe_load(json_str) or {}

    def get_config(self) -> Dict[str, Any]:
        """Get the loaded configuration as a dictionary."""
        return self._config
    
    def get(self, key: str, default: Any = None) -> Any:

        return self._config.get(key, default)