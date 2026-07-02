# Copyright (c) 2022-2024, NVIDIA CORPORATION. All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto. Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.
#

import gc
import asyncio

import carb
import carb.settings
import omni
import omni.kit.app
import omni.timeline
import omni.ui as ui
import omni.usd
from omni.physx import acquire_physx_interface

from .config import ConfigLoader
from .spawner import Spawner
from .ui import UIBuilder
from .utils.fps_monitor import HeadlessFpsMonitor
from .utils.ros_clock_graph import IsaacRosClockGraph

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
        carb.log_info(f"Auspex Platform Interface on_startup: {ext_id}")
        self._config_loader = ConfigLoader()
        self._apply_render_quality()
        self._apply_sensor_motion_bvh()
        self._fps_monitor = HeadlessFpsMonitor(self._config_loader)
        self._fps_monitor.start()
        self._clock_publisher = IsaacRosClockGraph(self._config_loader)
        self._clock_publisher.start()
        self._spawner = Spawner(config=self._config_loader)
        self._ui_builder = UIBuilder(
            self._config_loader,
            on_play=self._spawner.on_play,
            on_pause=self._spawner.on_pause,
            on_stop=self._spawner.on_stop,
            on_clear_cache=self._spawner.clear_scene_cache,
        )
        self._window = None
        self._init_subscriptions()
        self._build_window()

        # Do not auto-start simulation by default.
        # If you want autostart enable the setting:
        #   /exts/auspex.platform_interface/auto_play_on_startup
        try:
            auto_play = True
            if auto_play and self._ui_builder:
                # Defer to a later frame so the USD stage is fully loaded first.
                asyncio.ensure_future(self._deferred_auto_play())
        except Exception as e:
            carb.log_error(f"Failed to evaluate auto_play_on_startup: {e}")

        carb.log_info("Auspex Platform Interface extension initialized")

    def _apply_render_quality(self):
        """Apply RTX render-quality settings from the active integration config.

        "low"/"medium" disable expensive eye-candy (global illumination,
        reflections, ambient occlusion, fancy AA) and force fast real-time
        lighting — much cheaper on the GPU. "high" leaves engine defaults
        untouched. Driven by render_quality in config.jsonnet.
        """
        try:
            quality = str(self._config_loader.get("render_quality", "high")).lower()
        except Exception:
            quality = "high"

        if quality == "high":
            carb.log_info("[Extension] render_quality=high; leaving RTX defaults")
            return

        # Common to low/medium: real-time path (never path-tracing) + DLSS.
        # /rtx/post/aa/op: 3 = DLSS.  /rtx/post/dlss/execMode: 0=Perf,1=Balanced,2=Quality
        settings = {
            "/rtx/rendermode": "RaytracedLighting",
            "/rtx/post/aa/op": 3,
        }
        if quality == "medium":
            settings.update({
                "/rtx/post/dlss/execMode": 1,            # balanced
                "/rtx/indirectDiffuse/enabled": False,   # global illumination off
                "/rtx/ambientOcclusion/enabled": True,
                "/rtx/reflections/enabled": True,
            })
        else:  # "low" (and any unknown value falls through to cheapest)
            quality = "low"
            settings.update({
                "/rtx/post/dlss/execMode": 0,            # performance
                "/rtx/indirectDiffuse/enabled": False,   # global illumination off
                "/rtx/ambientOcclusion/enabled": False,
                "/rtx/reflections/enabled": False,
                "/rtx/translucency/enabled": False,
                "/rtx/directLighting/sampledLighting/enabled": True,
            })

        s = carb.settings.get_settings()
        applied = []
        for key, value in settings.items():
            try:
                s.set(key, value)
                applied.append(key)
            except Exception as e:
                carb.log_warn(f"[Extension] Could not set {key}={value}: {e}")
        carb.log_info(f"[Extension] render_quality={quality}; applied {len(applied)} RTX settings")

    def _apply_sensor_motion_bvh(self):
        """Enable RTX sensor motion BVH before any lidar sensors are spawned."""
        try:
            enabled = bool(self._config_loader.get("enable_motion_bvh", True))
        except Exception:
            enabled = True

        if not enabled:
            carb.log_info("[Extension] enable_motion_bvh=false; leaving RTX sensor motion BVH defaults")
            return

        settings = {
            "/renderer/raytracingMotion/enabled": True,
            "/renderer/raytracingMotion/enableHydraEngineMasking": True,
            "/renderer/raytracingMotion/enabledForHydraEngines": "0",
        }
        s = carb.settings.get_settings()
        applied = []
        for key, value in settings.items():
            try:
                if isinstance(value, bool):
                    s.set_bool(key, value)
                else:
                    s.set_string(key, value)
                applied.append(key)
            except Exception as e:
                carb.log_warn(f"[Extension] Could not set {key}={value}: {e}")
        carb.log_info(f"[Extension] sensor motion BVH enabled; applied {len(applied)} RTX settings")

    async def _deferred_auto_play(self):
        """Wait for the USD stage to be fully ready, then start playback."""
        # Give Kit a few frames to finish loading the stage.
        app = omni.kit.app.get_app()
        for _ in range(10):
            stage = omni.usd.get_context().get_stage()
            if stage and stage.GetRootLayer():
                break
            await app.next_update_async()
        else:
            carb.log_warn("[Extension] Stage not ready after 10 frames; starting anyway")

        # One more frame to let other extensions settle.
        await app.next_update_async()
        self._ui_builder.press_play()
        carb.log_info("[Extension] Deferred auto-play triggered")



    def _init_subscriptions(self):
        """Initialize timeline, physics, and stage subscriptions."""
        self._timeline = omni.timeline.get_timeline_interface()
        stream = self._timeline.get_timeline_event_stream()
        self._timeline_event_sub = stream.create_subscription_to_pop(self._on_timeline_event)
        carb.log_info("Auspex Platform Interface: timeline subscription created")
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
            event_type = int(event.type)
            carb.log_info(f"Timeline event received: {event_type}")

            # Forward timeline events to UI builder (do not block spawner)
            try:
                if self._ui_builder:
                    self._ui_builder.on_timeline_event(event)
            except Exception as ui_error:
                carb.log_error(f"UI timeline handler failed: {ui_error}")

            try:
                if self._clock_publisher:
                    self._clock_publisher.on_timeline_event(event)
            except Exception as clock_error:
                carb.log_error(f"ROS clock timeline handler failed: {clock_error}")
            
            # Handle platform spawning logic
            if event_type == int(omni.timeline.TimelineEventType.PLAY):
                carb.log_info("Timeline event: PLAY")
                if  self._spawner:
                    self._spawner.on_play()
                else:
                    carb.log_warn("Spawner not initialized on PLAY event")
                    
                # Setup physics subscription for UI callbacks
                self._setup_physics_subscription()
                    
            elif event_type in [int(omni.timeline.TimelineEventType.STOP), int(omni.timeline.TimelineEventType.PAUSE)]:
                carb.log_info(f"Timeline event: {'STOP' if event_type == int(omni.timeline.TimelineEventType.STOP) else 'PAUSE'}")
                
                if event_type == int(omni.timeline.TimelineEventType.STOP):
                    # Cleanup spawned platforms on stop
                    if self._spawner:
                        self._spawner.on_stop()
                elif event_type == int(omni.timeline.TimelineEventType.PAUSE):
                    if self._spawner:
                        self._spawner.on_pause()
                
                # Cleanup physics subscription
                self._cleanup_physics_subscription()
        
        except Exception as e:
            carb.log_error(f"Error in timeline event handler: {e}")
    
    def _on_stage_event(self, event):
        """Handle stage events and forward to UI builder."""
        try:
            try:
                if self._clock_publisher:
                    self._clock_publisher.on_stage_event(event)
            except Exception as clock_error:
                carb.log_error(f"ROS clock stage handler failed: {clock_error}")

            if self._ui_builder:
                self._ui_builder.on_stage_event(event)
        except Exception as e:
            carb.log_error(f"Error in stage event handler: {e}")
    
    def _on_physics_step(self, step: float):
        """Handle physics steps and forward to UI builder."""
        try:
            if self._fps_monitor:
                self._fps_monitor.on_physics_step(step)
            if self._clock_publisher:
                self._clock_publisher.on_physics_step(step)
            if self._ui_builder:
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
            if self._ui_builder:
                self._ui_builder.cleanup()
                self._ui_builder = None
            
            # Cleanup UI window
            if self._window:
                self._window.destroy()
                self._window = None
            
            # Cleanup physics subscription
            self._cleanup_physics_subscription()

            # Cleanup FPS monitor
            if self._fps_monitor:
                self._fps_monitor.stop()
                self._fps_monitor = None

            # Cleanup ROS clock publisher
            if self._clock_publisher:
                self._clock_publisher.stop()
                self._clock_publisher = None
            
            # Cleanup timeline subscription
            if self._timeline_event_sub:
                self._timeline_event_sub.unsubscribe()
                self._timeline_event_sub = None
            
            # Cleanup stage event subscription
            if self._stage_event_sub:
                self._stage_event_sub.unsubscribe()
                self._stage_event_sub = None
            
            # Shutdown spawner to clean up Pegasus interface
            if self._spawner:
                self._spawner.on_stop()
                self._spawner.shutdown()
                self._spawner = None
            
            gc.collect()
            carb.log_info("Auspex Platform Interface extension shutdown complete")
            
        except Exception as e:
            carb.log_error(f"Error during extension shutdown: {e}")
