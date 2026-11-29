# User text: the user as one more sensor of the robot

Three variants of one robot, so the boundary can be compared on the same job. The robot is a 1-DOF pendulum twin with the skills home, swing, hold, jog, stop and e-stop. Each variant runs the same scripted session:
- three users: `zach` (priority 100), `goal_owner_agent` (50), and a `guest` with no motion permission;
- a `/status` query, free text "please go home", and two requests in the same tick;
- a normal "stop" mid-swing, a teleop jog, and an e-stop that preempts a queued `/home` from zach.

## What Zach decided (Daily Note, 2026-11-29)

- The user is a sensor. "UserRequest Stream and UserResponse Actuator basically... TextStream is really the thing no? text is generic IO, the robot inside can parse it... all user requests of any type can always go through there... it could possibly be like a Teleop input stream as well... thats almost like another sensor. UserTextStream is for this particular input modality from the user. Internally then we are parsing that."
- Streams only, never a blocking request/response: "Sensors only stream data... we only stream out actions... intentional as we don't want strange blocking requests".
- Every request gets an answer, at least a confirmed receipt.
- One stream, many users. Each user (source) has permissions and a priority.
- Most stops are requests the robot handles intelligently: it decelerates to rest, then holds, like a car pulling over rather than pulling the plug. E-stop is checked first every tick in the behaviour-tree-style supervisor, so it can never be blocked. A normal stop is handled whenever it is most suitable. No separate bypass wire is needed.
- Queries ("status", "where are you") are text in too, and the robot answers from the state it has.
- Front-ends are a CLI, a chat (slash commands like Claude Code's, plus free text) and a Python SDK, and they all feed the same one stream.

## The three variants

**V1, `UserTextStream`: text only** ([v1_text_stream.py](v1_text_stream.py)). It has one input, `user_text`, which carries a `UserText(stamp, source, text)` per line, and one reply stream, `user_reply`, which carries `RobotText(stamp, in_reply_to, text)`. A slash command and free text arrive the same way, and the `TextParser` inside the robot turns either into an intent. A reply ties to its line by `source@stamp`, because text has no id of its own. Teleop is text too (`/jog 40` per sample), so every sample gets a receipt.
`env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.user_text.v1_text_stream`

**V2, `UserRequest` stream: typed requests, with text as one modality** ([v2_request_stream.py](v2_request_stream.py)). It has one input, `user_requests`, and anything on it is a `UserRequest` (`header`, `request_id`, `source`, and the user's raw `text` on every kind):
- `TextRequest`, from chat or voice, is parsed in the robot;
- `CommandRequest(verb, args)`, from the CLI or SDK, is already parsed at the edge;
- `TeleopRequest(name, velocity)` is a teleop sample in rad/s (the edge converts the user's degrees).

Out comes `user_response`, a batch of `UserResponse(header, request_id, status, text)` that walks received → accepted | refused → running → done (or answer, for a query). The caller follows its own id.
V2 is Zach's default pick (2026-11-29), so these types live in robot_msgs (`from robot_msgs.interaction import ...`) for every robot; only the per-tick batch `UserResponses` stays in the example.
`env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.user_text.v2_request_stream`

**V3, one sensor per modality** ([v3_sensor_per_modality.py](v3_sensor_per_modality.py)). There are three inputs:
- `user_text`, as in V1;
- `teleop`, a `TeleopVelocity` sample stream with no receipt per sample;
- `estop`, an `EstopButton(pressed)` level, like the physical button.

Each input has its own reader, and the three readers are fanned into the supervisor's one intent input (a list of writers). Replies come back as V1's text.
`env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.user_text.v3_sensor_per_modality`

All three share everything behind the boundary ([common.py](common.py)):
- the one skills table;
- the permission table (a `Config` field of the supervisor);
- `Supervisor`, which runs one pass per tick in this order: e-stop first, then permission, queries, reset/latched, stop, and motion by priority;
- `PendulumSkills`;
- the pendulum interface (`hardware="twin" | "real"`, swapped whole; `RealPendulumHwi` raises `BackendUnavailable`).

WHY shared: this way the comparison is of the boundary contract alone.

## Front-ends: one table, one stream

Chat's slash commands, the CLI's verbs and the SDK's methods are all generated from `common.SKILLS`, so they cannot drift (a test pins it). Every front-end appends to the same stream through `common.Driver`.

- Chat (interactive; ticks at 50 Hz while you type). Use `@guest /swing` to send one line as another user, `/as guest` to switch who you are, and `/quit` to leave.
  `env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.user_text.chat --variant 1`
- Chat with piped input. Each line is sent, then the twin runs 1 s of sim time:
  `printf '/status\n@guest /swing\nplease go home\n' | env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.user_text.chat --variant 2`
- CLI one-shot:
  `env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.user_text.cli --variant 2 home`
- SDK: `Robot(variant=2)` has `.say("please go home", source="guest")`, `.home()`, `.jog(30)`, `.estop()`, `.step(seconds)`, `.replies()` and `.wait_for(key)`.

Tests: `cd ~/like_keras && unshare -rn .venv/bin/python -m pytest -q -p no:cacheprovider tests/test_user_text.py`

## Comparison

| Criterion | V1 text stream | V2 request stream | V3 sensor per modality |
|---|---|---|---|
| Streams in | One | One | Three (text, teleop, e-stop) |
| Where parsing happens | Always in the robot | In the robot for text; at the edge for CLI/SDK commands and teleop | In the robot for text; none needed for teleop and the button |
| How e-stop is guaranteed | The supervisor checks it first every tick, from any permitted source | Same | Same, plus the button is a separate wire that could also be wired straight to the drive. The button carries no user: the robot knows *that* it was pressed, not *who* pressed it |
| How replies tie to requests | By `source@stamp`. Two lines from one source in one tick collide | By the sender's `request_id`, with a typed lifecycle (received / accepted / refused / running / done) | Text as in V1. Teleop gets one "accepted" and one "done", not one reply per sample |
| How a teleop modality fits | Awkwardly: `/jog 40` as text at the stick rate, with a receipt per sample | As a `TeleopRequest` on the same stream; still a receipt per sample | Naturally: a sample stream with no receipts. It is the sensor it is |
| Ease of mocking and replay | Easiest: a list of strings is the whole input | Easy: one typed stream. A recording needs the message types (a union) | Hardest: three streams whose relative order matters, plus the clock |
| What a new modality costs | Nothing at the port (it is text); a parser rule | A new `UserRequest` subclass plus one reader branch | A new input on the System, a new reader, and one more fan-in writer |

All three are deterministic. Replaying the recorded stream through JSON gives the identical transcript (tested).

## like_keras gaps hit (worked around in the example)

1. **An output port sends one message per step.** One tick may answer several requests, so replies travel as a batch (`Replies`, `RobotTexts`, `UserResponses`), not as single `RobotText` messages.
2. **`update()` hands back the newest held output, even one sent on an earlier step.** A stream reader can't tell a new batch from an old one, so each batch carries a `seq` and the driver skips batches it has already seen.
3. **A component can't both tick on a clock and drain a queue.** With a queue input, an eager step runs the leaf once per queued message and never on a tick alone. So the parser and readers hold the queue (`queue=64`, so every line is read), and the hop to the supervisor is latest + fresh. A burst inside one tick is fed as one `update(user_text=...)` per message, followed by an `update(tick=...)`. Placed, this hop would need a queue that also ticks.
4. **A typed System input takes one class, not a union.** V2's union is a base class (`UserRequest`) with subclasses, which `issubclass` type-checking accepts. Placed, a codec would need A51's JSON child for it.

## Evidence

Full transcripts are in `reports/media/user-text-2026-11-29/` (`v1.txt`, `v2.txt`, `v3.txt` for the scripted session; `chat_v1.txt`, `chat_v2.txt`, `chat_v3.txt` for a piped chat session).
