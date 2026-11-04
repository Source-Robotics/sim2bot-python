"""Describe a whole scene as a dict, check it with a dry run, then apply it.

The same document shape comes back from `scene.spec()`, so a scene can be read,
edited and applied again; items keep their ids.

    python examples/scene_from_spec.py
"""

from __future__ import annotations

import json

from sim2bot import Sim

SPEC = {
    "environment": "grid-lab-blue",
    "robots": [{"name": "arm", "model": "ur5e", "at": [0, 0], "yaw": 0}],
    "objects": [
        {"name": "bench", "kind": "table", "at": [0.6, 0, 0], "size": [0.5, 0.9, 0.35]},
        {"name": "red box", "kind": "cube", "on": "bench", "size": [0.05, 0.05, 0.05], "color": "#d83a3a"},
        {"name": "blue box", "kind": "cube", "next_to": "red box", "side": "+y", "gap": 0.08,
         "size": [0.05, 0.05, 0.05], "color": "#3a6ad8"},
    ],
    "cameras": [{"name": "front", "at": [1.4, 0, 0.8], "look_at": "bench", "fov": 45}],
    "lights": [{"name": "key", "kind": "spot", "at": [0.6, 0.4, 1.6], "look_at": "bench"}],
}

with Sim(auto_bridge=True, wait_for_sim=True) as sim:
    check = sim.scene.apply(SPEC, dry_run=True)
    print(check)  # what would happen, with the poses it would use

    sim.scene.apply(SPEC)
    print(json.dumps(sim.scene.spec(), indent=2))
