# Protocol fixtures

One example message per type, in the wire format described in
[`../docs/protocol.md`](../docs/protocol.md). `v1` is the protocol version, not
the package version.

These files are the contract between three implementations:

| Implementation | Checks itself against these files |
| --- | --- |
| this Python client | `tests/test_fixtures.py` |
| the Sim2Bot browser app | its own suite, against a copy of this directory |
| anything you write | your tests, against the same files |

So a change here is a change to the protocol. Adding an optional field is
backwards compatible; renaming or removing one is not, and needs a version bump
and a `CHANGELOG.md` entry.

Fields that appear in a fixture are required unless `docs/protocol.md` says
otherwise. A message may carry more than the fixture shows — the client always
addresses a robot index, for example, while `stop.json` leaves it out to show
that it is optional.

## Requests and replies (SDK 0.2)

Added without changing anything above, so they stay in `v1`:

| Fixture | Shows |
| --- | --- |
| `request_scene_apply.json` | a batch of scene edits; the second refers to the first by its batch `key` |
| `request_scene_spec.json` | a whole-scene document, as a dry run |
| `reply_scene_apply.json` | the browser's answer: ids, poses, sizes, what each rests on |
| `reply_error.json` | a refusal with a code, a hint and suggestions |
| `reply_part.json`, `reply_with_parts.json` | a binary result (here a 1×1 PNG) in base64 parts, then the reply that counts them |
| `joint_position_ack.json`, `reply_command_ack.json` | a command with an `id`, addressed by stable robot id, and its acknowledgement |
| `hello_simulator.json` | a simulator hello announcing the robot's catalogue `model` and the browser's `app` capabilities |
| `request_ui_set.json` | a script's panel (buttons, a switch, a status line) drawn in the tab, renewed within its `ttl` |
| `ui_event.json` | a press on that panel, sent from the tab to the controllers in the room |
