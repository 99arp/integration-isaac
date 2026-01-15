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
import json
from pathlib import Path

import omni
import omni.usd
from .platform_spawner import PlatformSpawner
import carb
import omni.timeline
import carb.settings

"""
This file serves as a basic template for the standard boilerplate operations
that make a UI-based extension appear on the toolbar.

This implementation is meant to cover most use-cases without modification.
Various callbacks are hooked up to a seperate class UIBuilder in .ui_builder.py
Most users will be able to make their desired UI extension by interacting solely with
UIBuilder.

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
        """Initialize extension and spawn drones only (no UI)."""
        self.ext_id = ext_id
        self._settings_dict = carb.settings.get_settings().create_dictionary_from_settings("exts/auspex.platform_interface")

        self._airsim_settings_path = self._settings_dict.get("airsim_settings", "")
        self._px4_dir = self._settings_dict.get("px4_dir", "")
        self._enable_ros2 = bool(self._settings_dict.get("enable_ros2", False))
        self._publish_graphical = bool(self._settings_dict.get("publish_graphical_sensors", True))
        self._auto_spawn_on_play = bool(self._settings_dict.get("auto_spawn_on_play", False))

        self._platform_spawner = PlatformSpawner(
            airsim_settings_path=self._airsim_settings_path,
            px4_dir=self._px4_dir,
            enable_ros2=self._enable_ros2,
            publish_graphical_sensors=self._publish_graphical,
        )
        self._spawned_prim_paths = []
        self._spawning_in_progress = False
        
        # Timeline event subscription
        self._timeline = omni.timeline.get_timeline_interface()
        stream = self._timeline.get_timeline_event_stream()
        self._timeline_event_sub = stream.create_subscription_to_pop(self._on_timeline_event)

        if self._auto_spawn_on_play:
            asyncio.ensure_future(self._try_spawn_platforms())

            
    def _on_timeline_event(self, event):
        if event.type == int(omni.timeline.TimelineEventType.PLAY):
            print("Timeline event: PLAY")
            # Only spawn if not already spawned and not currently spawning
            spawned_exists = hasattr(self, '_spawned_prim_paths') and self._spawned_prim_paths
            spawning_in_progress = hasattr(self, '_spawning_in_progress') and self._spawning_in_progress
            
            if not spawned_exists and not spawning_in_progress:
                self._spawning_in_progress = True
                asyncio.ensure_future(self._try_spawn_platforms())
                
        elif event.type in [int(omni.timeline.TimelineEventType.STOP), int(omni.timeline.TimelineEventType.PAUSE)]:
            print(f"Timeline event: {'STOP' if event.type == int(omni.timeline.TimelineEventType.STOP) else 'PAUSE'}")
            if hasattr(self, '_spawned_prim_paths') and self._spawned_prim_paths:
                asyncio.ensure_future(self._cleanup_drones())

    def on_shutdown(self):
        # Cleanup timeline subscription
        if hasattr(self, '_timeline_event_sub') and self._timeline_event_sub:
            self._timeline_event_sub.unsubscribe()
            self._timeline_event_sub = None
        
        # Cleanup drones if any exist
        if hasattr(self, '_spawned_prim_paths') and self._spawned_prim_paths:
            asyncio.ensure_future(self._cleanup_drones())
        
        # Shutdown platform spawner to clean up Pegasus interface
        if hasattr(self, '_platform_spawner') and self._platform_spawner:
            self._platform_spawner.shutdown()
        
        gc.collect()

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

