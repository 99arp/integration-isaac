# Copyright (c) 2022-2024, NVIDIA CORPORATION. All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto. Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.
#

import yaml
from pathlib import Path
from typing import Dict, Any, Optional
import carb


class ConfigLoader:
    """Handles loading and parsing of YAML configuration files for the platform interface."""
    
    def __init__(self, config_path: Optional[str] = None):
        """Initialize the config loader.
        
        Args:
            config_path: Path to the YAML config file. If None, uses default settings.
        """
        self._config_path = config_path
        self._config_data = {}
        self._default_config = {
            'airsim_settings': "~/Documents/AirSim/settings.json",
            'px4_dir': "~/Documents/installs/PX4-Autopilot",
            'enable_ros2': False,
            'publish_graphical_sensors': True,
            'auto_spawn_on_play': False,
            'default_scene': {
                'ground_plane': True,
                'ground_plane_size': 400.0,
                'ground_plane_color': [0.1, 0.4, 0.8],
                'physics_enabled': True,
                'lighting': {
                    'intensity': 100000,
                    'radius': 2,
                    'position': [6.5, 0, 12],
                    'dome_intensity': 500.0,
                    'dome_texture': None,
                    'dome_color': [1.0, 1.0, 1.0]
                }
            },
            'ui_settings': {
                'show_load_default_scene': True,
                'show_timeline_controls': True,
                'physics_dt': 1.0/60.0,
                'rendering_dt': 1.0/60.0
            }
        }
        
        self._load_config()
    
    def _load_config(self):
        """Load configuration from YAML file or use defaults."""
        if self._config_path and Path(self._config_path).exists():
            try:
                with open(self._config_path, 'r') as f:
                    self._config_data = yaml.safe_load(f) or {}
                carb.log_info(f"Loaded configuration from {self._config_path}")
            except Exception as e:
                carb.log_warn(f"Failed to load config from {self._config_path}: {e}")
                self._config_data = {}
        else:
            self._config_data = {}
            if self._config_path:
                carb.log_warn(f"Config file not found: {self._config_path}, using defaults")
    
    def get(self, key: str, default: Any = None) -> Any:
        """Get a configuration value with fallback to defaults.
        
        Args:
            key: Configuration key (supports dot notation for nested values)
            default: Default value if key not found
            
        Returns:
            Configuration value
        """
        # Support dot notation for nested keys
        keys = key.split('.')
        
        # Try to get from loaded config first
        value = self._config_data
        try:
            for k in keys:
                value = value[k]
            return value
        except (KeyError, TypeError):
            pass
        
        # Fall back to default config
        value = self._default_config
        try:
            for k in keys:
                value = value[k]
            return value
        except (KeyError, TypeError):
            return default
    
    def get_all(self) -> Dict[str, Any]:
        """Get the complete configuration dictionary.
        
        Returns:
            Merged configuration with loaded values taking precedence over defaults
        """
        merged = self._default_config.copy()
        self._merge_dicts(merged, self._config_data)
        return merged
    
    def _merge_dicts(self, base: Dict[str, Any], override: Dict[str, Any]):
        """Recursively merge configuration dictionaries.
        
        Args:
            base: Base dictionary to merge into
            override: Override dictionary with new values
        """
        for key, value in override.items():
            if isinstance(value, dict) and key in base and isinstance(base[key], dict):
                self._merge_dicts(base[key], value)
            else:
                base[key] = value
    
    def save_config(self, output_path: str):
        """Save current configuration to a YAML file.
        
        Args:
            output_path: Path where to save the configuration
        """
        try:
            config_to_save = self.get_all()
            with open(output_path, 'w') as f:
                yaml.dump(config_to_save, f, default_flow_style=False, indent=2)
            carb.log_info(f"Configuration saved to {output_path}")
        except Exception as e:
            carb.log_error(f"Failed to save configuration to {output_path}: {e}")
    
    def reload(self):
        """Reload configuration from the file."""
        self._load_config()