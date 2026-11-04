"""A scripted pick and place: take the apple, put it in the basket.

A real grasp: the fingers close around the apple's middle and friction holds
it while the arm carries it. Every move is a smooth, straight line
(`move_linear`): the browser solves the whole line first, and the arm follows
it as one timed trajectory, so the hand arrives within a millimetre or two of
where it is sent. That matters here: the Franka opens to 8 cm and the apple is
7.5 cm wide.

Run examples/build_scene.py first, or build any scene with an arm, an object
called "apple" and one called "basket".

    python examples/scripted_pick.py
"""

from __future__ import annotations

from sim2bot import Sim, Unreachable

with Sim(auto_bridge=True, wait_for_sim=True) as sim:
    if sim.paused:
        sim.resume()
    arm = sim.robot()  # the first robot in the scene
    apple = sim.scene.object("apple")
    basket = sim.scene.object("basket")

    arm.go_home(wait=True)
    if not arm.has_gripper:
        raise SystemExit(f"{arm.name} has no gripper to pick with.")
    arm.open_gripper()

    try:
        arm.move_linear(apple.pose.above(0.12))  # hover over it
        arm.move_linear(apple.pose.above(0.0))   # straight down: fingers either side of its middle
    except Unreachable as error:
        raise SystemExit(f"The arm cannot reach the apple: {error}")
    grasp = arm.grasp(apple)  # close, wait for the fingers to stop, check what they hold
    if not grasp:
        raise SystemExit(f"Missed the apple: the fingers touch {grasp.touching or 'nothing'}.")
    print(f"Holding the apple, squeezed with {grasp.squeeze:.1f} N, fingers {grasp.opening * 1000:.0f} mm apart")

    arm.move_linear(apple.pose.above(0.15))   # lift
    arm.move_linear(basket.pose.above(0.15))  # carry
    arm.open_gripper()
    sim.run_for(1.0)  # let it drop in
    arm.go_home(wait=True)

    a, b, size = apple.pose.position, basket.pose.position, basket.size
    inside = abs(a[0] - b[0]) < size[0] / 2 and abs(a[1] - b[1]) < size[1] / 2
    print("The apple is at", tuple(round(v, 3) for v in a), "- in the basket" if inside else "- not in the basket")
