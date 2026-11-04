"""How closely does a Sim2Bot arm follow a streamed hand? A teleop benchmark.

The same as `sim2bot benchmark --compare`: without and with velocity
feedforward, physics on the page and on its own thread, and Dynamics "Hybrid"
(the arm placed exactly where it is told). A panel in the Sim2Bot tab runs it
and says what to switch next; results go to sim2bot_benchmark.json. The scene
is replaced by a lone Franka; Undo brings yours back.

    python examples/teleop_benchmark.py
    sim2bot benchmark                      # just your setup as it is, at 60 and 100 Hz
"""

from sim2bot.benchmark import main

raise SystemExit(main(["--compare"]))
