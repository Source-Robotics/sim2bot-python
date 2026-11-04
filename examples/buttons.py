"""Buttons in the Sim2Bot tab that run this script's functions.

The script puts a panel over the 3D view: build the scene, pick the apple
into the basket, put it back, send the arm home. Each button runs a function
below; while one runs, the panel shows the script is busy and the other
buttons wait. With "Keep picking" on, picks repeat until you press Stop,
which lets the current pick finish first.

Run it, open Sim2Bot, sign in, click Tools -> Bridge -> Connect, and use the
panel at the top right. Ctrl+C here takes the panel away.

    python examples/buttons.py
"""

from __future__ import annotations

from sim2bot import Sim, Sim2BotError

TABLE_TOP = 0.4  # the table below is 0.4 m tall
# Off the table's middle: a Franka at home holds its hand 12 cm above it, and
# the scene engine keeps a can's worth of space under the hand clear.
APPLE_SPOT = (0.5, 0.1, TABLE_TOP)

with Sim(auto_bridge=True, wait_for_sim=True) as sim:
    panel = sim.panel("Pick demo")
    status = panel.text("Ready.")
    count = panel.text(0, label="Apples in the basket")

    def parts():
        """The arm, the apple and the basket, or None when the scene lacks them."""
        names = {item.name for item in sim.scene.objects()}
        if not {"apple", "basket"} <= names:
            return None
        return sim.robot(), sim.scene.object("apple"), sim.scene.object("basket")

    def action(function):
        """Report a failure on the panel instead of a traceback in the terminal."""

        def run():
            try:
                function()
            except Sim2BotError as error:
                status.value = f"Stopped: {error.message}"

        return run

    @panel.button("Build the scene", style="primary", hint="Table, apple, can, basket and a Franka")
    @action
    def build():
        status.value = "Building..."
        scene = sim.scene
        with scene.batch(clear=True, environment="studio"):
            scene.add_robot("franka-emika-panda", at=(0, 0))
            table = scene.add_object("table", "table", at=(0.5, 0, 0), size=(0.5, 0.8, TABLE_TOP))
            apple = scene.add_object("apple", "apple", on=table, at=APPLE_SPOT[:2])
            scene.add_object("coke", "can", on=table, next_to=apple, side="+y", gap=0.05)
            scene.add_object("orange-perforated-basket", "basket", on=table, at=(0.5, -0.25))
        scene.settle(seconds=0.5)
        count.value = 0
        pick.enabled = put_back.enabled = True
        status.value = "Scene ready. Pick the apple."

    def pick_once(arm, apple, basket):
        arm.go_home(wait=True)
        arm.open_gripper()
        status.value = "Reaching for the apple..."
        arm.move_linear(apple.pose.above(0.12))
        arm.move_linear(apple.pose.above(0.0))  # fingers either side of its middle
        status.value = "Grasping..."
        if not arm.grasp(apple):  # a real grasp: friction holds it, no attach
            arm.open_gripper()
            raise Sim2BotError("The fingers missed the apple.")
        status.value = "Carrying it to the basket..."
        arm.move_linear(apple.pose.above(0.15))
        arm.move_linear(basket.pose.above(0.15))
        arm.open_gripper()
        sim.run_for(1.0)
        a, b, size = apple.pose.position, basket.pose.position, basket.size
        if abs(a[0] - b[0]) < size[0] / 2 and abs(a[1] - b[1]) < size[1] / 2:
            count.value = int(count.value) + 1
        else:
            raise Sim2BotError("The apple slipped out of the fingers and missed the basket.")

    @panel.button("Pick the apple")
    @action
    def pick():
        found = parts()
        if found is None:
            status.value = "No apple and basket here. Build the scene first."
            return
        if sim.paused:
            sim.resume()
        while True:
            pick_once(*found)
            if not keep_picking or panel.stop_requested:
                break
            status.value = "Putting it back for another go..."
            found[1].move(at=APPLE_SPOT)
        found[0].go_home(wait=True)
        status.value = "Stopped." if panel.stop_requested else "Done. The apple is in the basket."

    @panel.button("Put the apple back")
    @action
    def put_back():
        found = parts()
        if found is None:
            status.value = "There is no apple to put back."
            return
        found[0].open_gripper()
        found[1].move(at=APPLE_SPOT)
        status.value = "The apple is back on the table."

    @panel.button("Home")
    @action
    def home():
        if sim.paused:
            sim.resume()
        sim.robot().go_home(wait=True)
        status.value = "Home."

    keep_picking = panel.toggle("Keep picking", hint="Repeat the pick until you press Stop")
    panel.stop_button()

    # Picking needs the scene; say so before anyone presses the button.
    pick.enabled = put_back.enabled = parts() is not None
    if not pick.enabled:
        status.value = "Ready. Build the scene first."

    panel.run()
