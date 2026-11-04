"""Build a pick-and-place scene from Python, check it, and look at it.

A table, an apple, a can beside it, a basket, a Franka and an overhead camera,
added in one batch (one model rebuild, one Undo step in the app). Then the
physics runs for a second to check nothing falls, and a picture is saved.

Run this script, then open Sim2Bot, sign in, and click Tools -> Bridge -> Connect.

    pip install sim2bot
    python examples/build_scene.py
"""

from __future__ import annotations

from sim2bot import SceneError, Sim

with Sim(auto_bridge=True, wait_for_sim=True) as sim:
    scene = sim.scene

    with scene.batch(clear=True, environment="studio"):
        arm = scene.add_robot("franka-emika-panda", at=(0, 0))
        # Within easy reach of a Franka with its gripper pointing down: the
        # table's middle half a metre in front of the base.
        table = scene.add_object("table", "table", at=(0.5, 0, 0), size=(0.5, 0.8, 0.4))
        # Not the very middle: the Franka holds its hand 12 cm above it at
        # home, and placement keeps the space under a robot's hand clear (the
        # can would not fit beside the apple there).
        apple = scene.add_object("apple", "apple", on=table, at=(0.5, 0.1))
        scene.add_object("coke", "can", on=table, next_to=apple, side="+y", gap=0.05)
        scene.add_object("orange-perforated-basket", "basket", on=table, at=(0.5, -0.25))
        scene.add_camera("overhead", at=(0.9, 0, 1.1), look_at=table)

    print(scene.describe())

    report = scene.settle(seconds=1.0)
    print(report)
    if not report.ok:
        print("Something fell over; see the list above.")

    sim.screenshot("three-quarter", path="scene.png")
    print("Saved a picture to scene.png")

    # A misspelt name fails with a suggestion and changes nothing.
    try:
        scene.add_object("aple", on=table)
    except SceneError as error:
        print("Refused:", error)
