# Copyright (c) 2022-2024, NVIDIA CORPORATION. All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto. Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.
#

"""UI Styles for Auspex Platform Interface."""

import omni.ui as ui


def get_button_styles():
    """Get button style definitions."""
    return {
        "load_scenario": {
            "Button": {
                "background_color": 0xFF4A90E2,  # Blue
                "border_color": 0xFF2E5A87,
                "border_width": 1,
                "font_size": 14
            },
            "Button:hovered": {
                "background_color": 0xFF5BA3FF
            },
            "Button:pressed": {
                "background_color": 0xFF3A7BC8
            }
        },
        "play": {
            "Button": {
                "background_color": 0xFF4CAF50,  # Green
                "border_color": 0xFF2E7D32,
                "border_width": 1,
                "font_size": 14
            },
            "Button:hovered": {
                "background_color": 0xFF66BB6A
            },
            "Button:pressed": {
                "background_color": 0xFF388E3C
            }
        },
        "pause": {
            "Button": {
                "background_color": 0xFFFF9800,  # Orange
                "border_color": 0xFFE65100,
                "border_width": 1,
                "font_size": 14
            },
            "Button:hovered": {
                "background_color": 0xFFFFB74D
            },
            "Button:pressed": {
                "background_color": 0xFFF57C00
            }
        },
        "stop": {
            "Button": {
                "background_color": 0xFFF44336,  # Red
                "border_color": 0xFFB71C1C,
                "border_width": 1,
                "font_size": 14
            },
            "Button:hovered": {
                "background_color": 0xFFEF5350
            },
            "Button:pressed": {
                "background_color": 0xFFD32F2F
            }
        },
        "clear": {
            "Button": {
                "background_color": 0xFF9C27B0,  # Purple
                "border_color": 0xFF4A148C,
                "border_width": 1,
                "font_size": 14
            },
            "Button:hovered": {
                "background_color": 0xFFBA68C8
            },
            "Button:pressed": {
                "background_color": 0xFF7B1FA2
            }
        },
        "disabled": {
            "Button": {
                "background_color": 0xFF616161,  # Gray
                "border_color": 0xFF424242,
                "border_width": 1,
                "font_size": 14
            }
        }
    }


def get_label_styles():
    """Get label style definitions."""
    return {
        "status": {
            "Label": {
                "color": 0xFFE0E0E0,
                "font_size": 12,
                "alignment": ui.Alignment.CENTER
            }
        },
        "header": {
            "Label": {
                "color": 0xFFFFFFFF,
                "font_size": 16,
                "alignment": ui.Alignment.CENTER
            }
        }
    }


def get_frame_styles():
    """Get frame style definitions."""
    return {
        "main_frame": {
            "CollapsableFrame": {
                "background_color": 0xFF2A2A2A,
                "border_color": 0xFF404040,
                "border_width": 1,
                "margin": 5,
                "padding": 10
            }
        }
    }


def get_layout_spacing():
    """Get standard spacing values for layouts."""
    return {
        "small": 3,
        "medium": 5,
        "large": 10
    }


def get_common_styles():
    """Get common UI styles combining all style categories."""
    styles = {}
    styles.update(get_button_styles())
    styles.update(get_label_styles())
    styles.update(get_frame_styles())
    return styles