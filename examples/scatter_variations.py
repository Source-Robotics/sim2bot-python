"""Many random-but-repeatable table layouts, one picture each.

Each variation clears the table's objects and scatters fruit with a new seed;
the same seed always gives the same layout, so a dataset can be regenerated.

    python examples/scatter_variations.py 5
"""

from __future__ import annotations

import sys

from sim2bot import Sim

count = int(sys.argv[1]) if len(sys.argv) > 1 else 5

with Sim(auto_bridge=True, wait_for_sim=True) as sim:
    scene = sim.scene
    with scene.batch(clear=True, environment="studio"):
        scene.add_robot("franka-emika-panda", at=(0, 0))
        scene.add_object("table", "table", at=(0.55, 0, 0), size=(0.6, 0.8, 0.4))
        scene.add_camera("overhead", at=(0.55, 0, 1.4), look_at="table", fov=55)

    for seed in range(count):
        # One edit for all of them: one rebuild, not one per object.
        leftovers = [item for item in scene.objects() if item.name != "table"]
        if leftovers:
            scene.remove(*leftovers)
        scene.scatter(["apple", "orange", "orange", "coke"], on="table", min_gap=0.04, seed=seed)
        settled = scene.settle(seconds=0.5)
        overhead = scene.cameras()[0]
        overhead.picture(width=640, height=480, path=f"layout_{seed:03d}.png")
        print(f"seed {seed}: {'stable' if settled.ok else 'something fell'}")
