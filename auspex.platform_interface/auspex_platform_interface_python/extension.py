# Copyright (c) 2022-2024, NVIDIA CORPORATION. All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto. Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.
#

import asyncio
import gc

import carb
import carb.settings
import omni
import omni.timeline
import omni.ui as ui
import omni.usd
from omni.physx import acquire_physx_interface

from .config import ConfigLoader
from .platform_spawner import PlatformSpawner
from .ui import UIBuilder

"""
This file serves as a basic template for the standard boilerplate operations
that make a UI-based extension appear on the toolbar.

This implementation covers platform spawning and provides a comprehensive UI
with scene controls, timeline controls, and scenario execution capabilities.

The extension supports YAML configuration files for flexible setup and 
integrates with the Auspex platform interface for drone simulation.

This class sets up standard useful callback functions in UIBuilder:
    on_menu_callback: Called when extension is opened
    on_timeline_event: Called when timeline is stopped, paused, or played
    on_physics_step: Called on every physics step
    on_stage_event: Called when stage is opened or closed
    cleanup: Called when resources such as physics subscriptions should be cleaned up
    build_ui: User function that creates the UI they want.
"""


class Extension(omni.ext.IExt):
    def on_startup(self, ext_id: str):
        """Initialize extension with UI and platform spawning capabilities."""
        self.ext_id = ext_id
        self._load_extension_settings()
        self._init_config()
        self._init_platform_spawner()
        self._init_ui()
        self._init_subscriptions()
        self._build_window()

        if self._auto_spawn_on_play:
            asyncio.ensure_future(self._try_spawn_platforms())

        carb.log_info("Auspex Platform Interface extension initialized")

    def _load_extension_settings(self):
        """Load extension settings from Carb."""
        self._settings_dict = carb.settings.get_settings().create_dictionary_from_settings(
            "exts/auspex.platform_interface"
        )
        self._config_yaml_path = self._settings_dict.get("config_yaml_path", "")

    def _init_config(self):
        """Initialize configuration loader and resolve settings."""
        self._config_loader = ConfigLoader(self._config_yaml_path if self._config_yaml_path else None)
        self._airsim_settings_path = self._config_loader.get("airsim_settings") or self._settings_dict.get(
            "airsim_settings", ""
        )
        self._px4_dir = self._config_loader.get("px4_dir") or self._settings_dict.get("px4_dir", "")
        enable_ros2 = self._config_loader.get("enable_ros2")
        self._enable_ros2 = enable_ros2 if enable_ros2 is not None else bool(self._settings_dict.get("enable_ros2", False))
        publish_graphical = self._config_loader.get("publish_graphical_sensors")
        self._publish_graphical = publish_graphical if publish_graphical is not None else bool(
            self._settings_dict.get("publish_graphical_sensors", True)
        )
        auto_spawn = self._config_loader.get("auto_spawn_on_play")
        self._auto_spawn_on_play = auto_spawn if auto_spawn is not None else bool(
            self._settings_dict.get("auto_spawn_on_play", False)
        )

    def _init_platform_spawner(self):
        """Initialize platform spawner and state."""
        self._platform_spawner = PlatformSpawner(
            airsim_settings_path=self._airsim_settings_path,
            px4_dir=self._px4_dir,
            enable_ros2=self._enable_ros2,
            publish_graphical_sensors=self._publish_graphical,
        )
        self._spawned_prim_paths = []
        self._spawning_in_progress = False

    def _init_ui(self):
        """Initialize UI builder."""
        self._ui_builder = UIBuilder(self._config_yaml_path if self._config_yaml_path else None)
        self._window = None

    def _init_subscriptions(self):
        """Initialize timeline, physics, and stage subscriptions."""
        self._timeline = omni.timeline.get_timeline_interface()
        stream = self._timeline.get_timeline_event_stream()
        self._timeline_event_sub = stream.create_subscription_to_pop(self._on_timeline_event)
        self._physics_sub = None
        self._stage_event_sub = None
        self._setup_stage_event_subscription()
    
    def _setup_stage_event_subscription(self):
        """Setup stage event subscription for UI callbacks."""
        try:
            stage_event_stream = omni.usd.get_context().get_stage_event_stream()
            self._stage_event_sub = stage_event_stream.create_subscription_to_pop(self._on_stage_event)
        except Exception as e:
            carb.log_error(f"Failed to setup stage event subscription: {e}")
    
    def _build_window(self):
        """Build the UI window for the extension."""
        try:
            if not self._window:
                self._window = ui.Window("Auspex Platform Interface", width=300, height=500)
                with self._window.frame:
                    self._ui_builder.build_ui()
        except Exception as e:
            carb.log_error(f"Failed to build UI window: {e}")

            
    def _on_timeline_event(self, event):
        """Handle timeline events and integrate with platform spawning and UI."""
        try:
            # Forward timeline events to UI builder
            if hasattr(self, '_ui_builder') and self._ui_builder:
                self._ui_builder.on_timeline_event(event)
            
            # Handle platform spawning logic
            if event.type == int(omni.timeline.TimelineEventType.PLAY):
                carb.log_info("Timeline event: PLAY")
                # Only spawn if not already spawned and not currently spawning
                spawned_exists = hasattr(self, '_spawned_prim_paths') and self._spawned_prim_paths
                spawning_in_progress = hasattr(self, '_spawning_in_progress') and self._spawning_in_progress
                
                if self._auto_spawn_on_play and not spawned_exists and not spawning_in_progress:
                    self._spawning_in_progress = True
                    asyncio.ensure_future(self._try_spawn_platforms())
                    
                # Setup physics subscription for UI callbacks
                self._setup_physics_subscription()
                    
            elif event.type in [int(omni.timeline.TimelineEventType.STOP), int(omni.timeline.TimelineEventType.PAUSE)]:
                carb.log_info(f"Timeline event: {'STOP' if event.type == int(omni.timeline.TimelineEventType.STOP) else 'PAUSE'}")
                
                if event.type == int(omni.timeline.TimelineEventType.STOP):
                    # Cleanup spawned platforms on stop
                    if hasattr(self, '_spawned_prim_paths') and self._spawned_prim_paths:
                        asyncio.ensure_future(self._cleanup_drones())
                
                # Cleanup physics subscription
                self._cleanup_physics_subscription()
        
        except Exception as e:
            carb.log_error(f"Error in timeline event handler: {e}")
    
    def _on_stage_event(self, event):
        """Handle stage events and forward to UI builder."""
        try:
            if hasattr(self, '_ui_builder') and self._ui_builder:
                self._ui_builder.on_stage_event(event)
        except Exception as e:
            carb.log_error(f"Error in stage event handler: {e}")
    
    def _on_physics_step(self, step: float):
        """Handle physics steps and forward to UI builder."""
        try:
            if hasattr(self, '_ui_builder') and self._ui_builder:
                self._ui_builder.on_physics_step(step)
        except Exception as e:
            carb.log_error(f"Error in physics step handler: {e}")
    
    def _setup_physics_subscription(self):
        """Setup physics step subscription."""
        try:
            if not self._physics_sub and self._timeline.is_playing():
                physx_interface = acquire_physx_interface()
                if physx_interface:
                    self._physics_sub = physx_interface.subscribe_physics_step_events(self._on_physics_step)
        except Exception as e:
            carb.log_error(f"Failed to setup physics subscription: {e}")
    
    def _cleanup_physics_subscription(self):
        """Cleanup physics step subscription."""
        try:
            if self._physics_sub:
                self._physics_sub.unsubscribe()
                self._physics_sub = None
        except Exception as e:
            carb.log_error(f"Failed to cleanup physics subscription: {e}")

    def on_shutdown(self):
        """Cleanup all resources on extension shutdown."""
        try:
            # Cleanup UI
            if hasattr(self, '_ui_builder') and self._ui_builder:
                self._ui_builder.cleanup()
                self._ui_builder = None
            
            # Cleanup UI window
            if hasattr(self, '_window') and self._window:
                self._window.destroy()
                self._window = None
            
            # Cleanup physics subscription
            self._cleanup_physics_subscription()
            
            # Cleanup timeline subscription
            if hasattr(self, '_timeline_event_sub') and self._timeline_event_sub:
                self._timeline_event_sub.unsubscribe()
                self._timeline_event_sub = None
            
            # Cleanup stage event subscription
            if hasattr(self, '_stage_event_sub') and self._stage_event_sub:
                self._stage_event_sub.unsubscribe()
                self._stage_event_sub = None
            
            # Cleanup drones if any exist
            if hasattr(self, '_spawned_prim_paths') and self._spawned_prim_paths:
                asyncio.ensure_future(self._cleanup_drones())
            
            # Shutdown platform spawner to clean up Pegasus interface
            if hasattr(self, '_platform_spawner') and self._platform_spawner:
                self._platform_spawner.shutdown()
                self._platform_spawner = None
            
            gc.collect()
            carb.log_info("Auspex Platform Interface extension shutdown complete")
            
        except Exception as e:
            carb.log_error(f"Error during extension shutdown: {e}")

    # ------------------------------------------------------------------
    # Drone / Platform spawning logic
    # ------------------------------------------------------------------
    async def _try_spawn_platforms(self):
        try:
            print("Spawning platforms...")
            if hasattr(self, '_platform_spawner') and self._platform_spawner:
                self._spawned_prim_paths = await self._platform_spawner.spawn_all()
            else:
                print("Platform spawner not available")
                self._spawned_prim_paths = []
        except Exception as e:
            print(f"Error spawning platforms: {e}")
            self._spawned_prim_paths = []
        finally:
            if hasattr(self, '_spawning_in_progress'):
                self._spawning_in_progress = False

    async def _cleanup_drones(self):
        """Clean up all spawned drones."""
        try:
            if hasattr(self, '_spawned_prim_paths') and self._spawned_prim_paths:
                print(f"Cleaning up {len(self._spawned_prim_paths)} drones...")
                if hasattr(self, '_platform_spawner') and self._platform_spawner:
                    await self._platform_spawner.cleanup_all(self._spawned_prim_paths)
                self._spawned_prim_paths = []
                print("Drone cleanup completed")
        except Exception as e:
            print(f"Error during drone cleanup: {e}")
            # Reset even on error, but only if the attribute exists
            if hasattr(self, '_spawned_prim_paths'):
                self._spawned_prim_paths = []

