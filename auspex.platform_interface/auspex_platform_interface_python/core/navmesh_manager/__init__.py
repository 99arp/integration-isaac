"""Tree proxy geometry for navigation avoidance.

This package only authors simple blocker cylinders at tree positions. It does
not bake navmeshes, create volumes, or run path queries.
"""

from .proxy import build_navmesh_proxy, build_tree_proxy_mesh

__all__ = [
    "build_navmesh_proxy",
    "build_tree_proxy_mesh",
]
