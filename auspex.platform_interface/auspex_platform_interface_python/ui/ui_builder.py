# Copyright (c) 2022-2024, NVIDIA CORPORATION. All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto. Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.
#

import omni.timeline
import omni.ui as ui
from isaacsim.core.api.world import World
from isaacsim.gui.components.element_wrappers import CollapsableFrame
from omni.usd import StageEventType
import carb

from ..config import ConfigLoader
from ..core import DefaultSceneManager
from .styles import get_button_styles, get_label_styles, get_layout_spacing


class UIBuilder:
    def __init__(self, config, on_play=None, on_pause=None, on_stop=None, on_clear_cache=None):
        # UI elements and state
        self._ui_elements = []
        self._buttons = {}
        self._labels = {}
        
        # Timeline and world state
        self._timeline = omni.timeline.get_timeline_interface()
        self._world = None
        self._scenario_loaded = False
        
        # Configuration and scene management
        self._config_loader = config
        self._scene_manager = DefaultSceneManager(self._config_loader)

        # Optional external callbacks (typically Extension/Spawner)
        self._on_play_cb = on_play
        self._on_pause_cb = on_pause
        self._on_stop_cb = on_stop
        self._on_clear_cache_cb = on_clear_cache
        
        # Get styles
        self._button_styles = get_button_styles()
        self._label_styles = get_label_styles()
        self._spacing = get_layout_spacing()
        
        carb.log_info("UIBuilder initialized")

    ###################################################################################
    #           The Functions Below Are Called Automatically By extension.py
    ###################################################################################

    def on_menu_callback(self):
        """Callback for when the UI is opened from the toolbar."""
        pass

    def on_timeline_event(self, event):
        """Callback for Timeline events (Play, Pause, Stop)
        Args:
            event (omni.timeline.TimelineEventType): Event Type
        """
        if event.type == int(omni.timeline.TimelineEventType.PLAY):
            self._update_button_states(playing=True)
        elif event.type == int(omni.timeline.TimelineEventType.PAUSE):
            self._update_button_states(paused=True)
        elif event.type == int(omni.timeline.TimelineEventType.STOP):
            self._update_button_states(stopped=True)
            
        self._update_status_display()

    def on_physics_step(self, step: float):
        """Callback for Physics Step.
        Args:
            step (float): Size of physics step
        """
        pass

    def on_stage_event(self, event):
        """Callback for Stage Events
        Args:
            event (omni.usd.StageEventType): Event Type
        """
        if event.type == int(StageEventType.OPENED):
            self._reset_ui_state()

    def cleanup(self):
        """Called when the stage is closed or the extension is hot reloaded."""
        try:
            if hasattr(self, '_scene_manager') and self._scene_manager:
                self._scene_manager.cleanup()
            
            self._ui_elements.clear()
            self._buttons.clear()
            self._labels.clear()
            
            carb.log_info("UIBuilder cleaned up")
        except Exception as e:
            carb.log_error(f"Error during UIBuilder cleanup: {e}")

    def build_ui(self):
        """Build the custom UI tool."""
        try:
            # Main scenario controls frame
            scenario_frame = CollapsableFrame("Scenario Controls", collapsed=False)
            
            with scenario_frame:
                with ui.VStack(spacing=self._spacing["medium"], height=0):
                    # Load Default Scenario Button
                    self._buttons["load_scenario"] = ui.Button(
                        "LOAD DEFAULT SCENARIO",
                        style=self._button_styles["load_scenario"],
                        height=40,
                        clicked_fn=self._on_load_default_scenario
                    )
                    
                    # Timeline Control Buttons
                    timeline_frame = CollapsableFrame("Timeline Controls", collapsed=False)
                    
                    with timeline_frame:
                        with ui.VStack(spacing=self._spacing["small"], height=0):
                            # Timeline buttons in a horizontal layout
                            with ui.HStack(spacing=self._spacing["small"]):
                                self._buttons["play"] = ui.Button(
                                    "PLAY",
                                    style=self._button_styles["play"],
                                    height=35,
                                    clicked_fn=self._on_play
                                )
                                
                                self._buttons["pause"] = ui.Button(
                                    "PAUSE",
                                    style=self._button_styles["pause"],
                                    height=35,
                                    clicked_fn=self._on_pause
                                )
                                
                                self._buttons["stop"] = ui.Button(
                                    "STOP",
                                    style=self._button_styles["stop"],
                                    height=35,
                                    clicked_fn=self._on_stop
                                )
                            
                            # Status label
                            self._labels["timeline_status"] = ui.Label(
                                "Timeline: STOPPED",
                                style=self._label_styles["status"],
                                alignment=ui.Alignment.CENTER
                            )
                    
                    # Clear/Nuke Stage Button
                    self._buttons["clear"] = ui.Button(
                        "CLEAR STAGE",
                        style=self._button_styles["clear"],
                        height=35,
                        clicked_fn=self._on_clear_stage
                    )

                    # Clear Scene Cache Button
                    self._buttons["clear_cache"] = ui.Button(
                        "CLEAR SCENE CACHE",
                        style=self._button_styles["clear"],
                        height=35,
                        clicked_fn=self._on_clear_cache
                    )
                    
                    # Scenario status label
                    self._labels["scenario_status"] = ui.Label(
                        "No scenario loaded",
                        style=self._label_styles["status"],
                        alignment=ui.Alignment.CENTER
                    )
            
            # Initialize button states
            self._reset_ui_state()
            
            carb.log_info("UI built successfully")
            
        except Exception as e:
            carb.log_error(f"Failed to build UI: {e}")

    def press_play(self):
        """Programmatically press the UI PLAY button."""
        self._on_play()

    ######################################################################################
    # Button Callback Functions
    ######################################################################################
    
    def _on_load_default_scenario(self):
        """Load the default scenario with ground plane."""
        try:
            carb.log_info("Loading default scenario...")
            
            # Load the default scene
            loaded_objects = self._scene_manager.load_default_scene()
            
            # Reset existing World instance to avoid duplicate object names
            if World.instance() is not None:
                World.instance().clear_instance()
                self._world = None

            # Create a new World instance
            physics_hz = float(self._config_loader.get('physics_hz', 60))
            physics_dt = 1.0 / physics_hz
            # Render rate decoupled from physics (demo.render_hz). Lower = less
            # GPU work/sec. Falls back to the legacy ui_settings.rendering_dt.
            render_hz = self._config_loader.get('render_hz', None)
            rendering_dt = (1.0 / float(render_hz)) if render_hz else \
                self._config_loader.get('ui_settings.rendering_dt', 1/60.0)
            self._world = World(
                physics_dt=physics_dt,
                rendering_dt=rendering_dt
            )
            
            # Add loaded objects to the World Scene
            for loaded_object in loaded_objects:
                self._world.scene.add(loaded_object)
            
            self._scenario_loaded = True
            self._update_scenario_status("Default scenario loaded")
            self._update_button_states(scenario_loaded=True)
            
            carb.log_info("Default scenario loaded successfully")
            
        except Exception as e:
            carb.log_error(f"Failed to load default scenario: {e}")
            self._update_scenario_status(f"Failed to load: {str(e)}")
    
    def _on_play(self):
        """Start timeline playback."""
        try:
            if not self._scenario_loaded:
                carb.log_warn("No scenario loaded - playing timeline without a scenario")

            # Spawner is triggered via the timeline PLAY event callback in
            # Extension._on_timeline_event, so we only start the timeline here.
            self._timeline.play()
            carb.log_info("Timeline playing")
        except Exception as e:
            carb.log_error(f"Failed to play timeline: {e}")
    
    def _on_pause(self):
        """Pause timeline playback."""
        try:
            if self._on_pause_cb:
                self._on_pause_cb()
            self._timeline.pause()
            carb.log_info("Timeline paused")
        except Exception as e:
            carb.log_error(f"Failed to pause timeline: {e}")
    
    def _on_stop(self):
        """Stop timeline playback."""
        try:
            if self._on_stop_cb:
                self._on_stop_cb()
            self._timeline.stop()
            carb.log_info("Timeline stopped")
        except Exception as e:
            carb.log_error(f"Failed to stop timeline: {e}")
    
    def _on_clear_stage(self):
        """Clear/nuke the entire stage."""
        try:
            carb.log_info("Clearing stage...")
            
            # Stop timeline first
            self._timeline.stop()
            
            # Clear World if it exists
            if self._world:
                self._world.clear_instance()
                self._world = None
            
            
            # Reset state
            self._scenario_loaded = False
            self._scene_manager.cleanup()
            
            # Update UI
            self._reset_ui_state()
            self._update_scenario_status("Stage cleared")
            
            carb.log_info("Stage cleared successfully")
            
        except Exception as e:
            carb.log_error(f"Failed to clear stage: {e}")
            self._update_scenario_status(f"Clear failed: {str(e)}")

    def _on_clear_cache(self):
        """Clear the cached USD scene so next play rebuilds the world."""
        try:
            removed = 0
            if self._on_clear_cache_cb:
                removed = int(self._on_clear_cache_cb() or 0)
            self._update_scenario_status(f"Scene cache cleared ({removed} file(s)). Rebuild on next Play.")
            carb.log_info(f"Scene cache cleared ({removed} file(s))")
        except Exception as e:
            carb.log_error(f"Failed to clear scene cache: {e}")
            self._update_scenario_status(f"Cache clear failed: {str(e)}")

    ######################################################################################
    # UI State Management Functions
    ######################################################################################
    
    def _update_button_states(self, playing=False, paused=False, stopped=False, scenario_loaded=None):
        """Update button enabled/disabled states based on timeline and scenario status."""
        try:
            # Determine current states if not provided
            if not any([playing, paused, stopped]):
                playing = self._timeline.is_playing()
                stopped = self._timeline.is_stopped()
                paused = not playing and not stopped
            
            if scenario_loaded is None:
                scenario_loaded = self._scenario_loaded
            
            # Update button states
            if "play" in self._buttons:
                # Play: enabled when not currently playing
                self._buttons["play"].enabled = not playing
                
            if "pause" in self._buttons:
                # Pause: enabled only when playing
                self._buttons["pause"].enabled = playing
                
            if "stop" in self._buttons:
                # Stop: enabled when playing or paused (not when already stopped)
                self._buttons["stop"].enabled = playing or paused
            
            # Load scenario and clear are always enabled
            if "load_scenario" in self._buttons:
                self._buttons["load_scenario"].enabled = True
                
            if "clear" in self._buttons:
                self._buttons["clear"].enabled = True

            if "clear_cache" in self._buttons:
                self._buttons["clear_cache"].enabled = True
                
        except Exception as e:
            carb.log_error(f"Failed to update button states: {e}")
    
    def _update_status_display(self):
        """Update the timeline status display."""
        try:
            if "timeline_status" in self._labels:
                if self._timeline.is_playing():
                    status_text = "Timeline: PLAYING"
                elif self._timeline.is_stopped():
                    status_text = "Timeline: STOPPED"
                else:
                    status_text = "Timeline: PAUSED"
                
                self._labels["timeline_status"].text = status_text
                
        except Exception as e:
            carb.log_error(f"Failed to update status display: {e}")
    
    def _update_scenario_status(self, message: str):
        """Update the scenario status display."""
        try:
            if "scenario_status" in self._labels:
                self._labels["scenario_status"].text = message
        except Exception as e:
            carb.log_error(f"Failed to update scenario status: {e}")
    
    def _reset_ui_state(self):
        """Reset UI to initial state."""
        try:
            self._scenario_loaded = False
            self._update_button_states(stopped=True, scenario_loaded=False)
            self._update_status_display()
            self._update_scenario_status("No scenario loaded")
        except Exception as e:
            carb.log_error(f"Failed to reset UI state: {e}")
