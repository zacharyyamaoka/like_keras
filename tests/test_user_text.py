"""The user as a sensor: three variants of one scripted session on a pendulum twin (examples/user_text).

    cd ~/like_keras && unshare -rn .venv/bin/python -m pytest -q -p no:cacheprovider tests/test_user_text.py

Written from the brief before the implementation (Zach, Daily Note 2026-11-29): streams only, every request answered
(at least a receipt), one stream / many users with permissions and priorities, e-stop checked first every tick,
a normal stop decelerates to rest, queries answered from the state the robot has.
"""

from __future__ import annotations

import contextlib
import importlib
import io
import json
import re

import pytest

from examples.user_text import common

VARIANTS = {1: "v1_text_stream", 2: "v2_request_stream", 3: "v3_sensor_per_modality"}


def frontend_of(variant: int):
    return importlib.import_module(f"examples.user_text.{VARIANTS[variant]}").FRONTEND


@pytest.fixture(scope="module", params=sorted(VARIANTS))
def session(request):
    return request.param, common.run_session(frontend_of(request.param))


def sent_at(result, at_s: float, source: str):
    """The input `source` sent at `at_s` (the first, if several)."""
    return next(sent for sent in result.sent if abs(sent.event.at_s - at_s) < 1e-9 and sent.event.source == source)


def replies_to(result, sent):
    return [reply.text for reply in result.replies if reply.about == sent.key]


def tick_at(result, at_s: float):
    return next(record for record in result.ticks if abs(record.stamp - at_s) < 1e-9)


def test_guest_is_refused_motion(session):
    _, result = session
    texts = replies_to(result, sent_at(result, 0.20, "guest"))
    assert any(text.startswith("refused") and "permission" in text for text in texts), texts
    assert not any(text.startswith("accepted") for text in texts), texts


def test_every_request_gets_at_least_a_receipt(session):
    variant, result = session
    for sent in result.sent:
        if variant == 3 and sent.event.text.startswith("/jog"):
            continue  # V3: teleop is a sensor stream, not a request: no receipt per sample (the trade-off it shows)
        assert replies_to(result, sent), f"no reply to {sent.event}"
    if variant == 3:  # but the teleop modality is still answered once it takes the robot
        jog_keys = {sent.key for sent in result.sent if sent.event.text.startswith("/jog")}
        assert any(reply.about in jog_keys and reply.text.startswith("accepted") for reply in result.replies)


def test_estop_acts_the_tick_it_arrives_despite_a_queued_higher_priority_request(session):
    _, result = session
    before, at = tick_at(result, 6.18), tick_at(result, 6.20)
    assert before.torque_on and not at.torque_on
    home = replies_to(result, sent_at(result, 6.20, "zach"))  # zach (priority 100) sent /home first, same tick
    assert any(text.startswith("refused") for text in home) and not any(text.startswith("accepted") for text in home)


def test_normal_stop_decelerates_to_rest_and_does_not_cut_torque(session):
    _, result = session
    stop_tick = result.ticks.index(tick_at(result, 3.60))
    after = result.ticks[stop_tick:stop_tick + 24]  # to 4.06 s: before the agent's 4.10 s /home
    before = result.ticks[stop_tick - 1].speed_deg_s
    assert before > 20.0  # mid-swing
    assert after[1].speed_deg_s > 0.8 * before  # not cut: one tick later it has barely slowed
    assert all(later.speed_deg_s < earlier.speed_deg_s for earlier, later in zip(after[:10], after[1:10]))
    assert all(record.torque_on for record in after)
    assert max(record.speed_deg_s for record in after[1:]) <= after[0].speed_deg_s + 2.0
    assert after[-1].speed_deg_s < 1.0 and after[-1].skill == "hold"
    assert any(text.startswith("done") for text in replies_to(result, sent_at(result, 3.60, "zach")))


def test_status_answer_carries_the_angle_in_degrees(session):
    _, result = session
    texts = replies_to(result, sent_at(result, 0.10, "zach"))
    answer = next(text for text in texts if text.startswith("answer"))
    shown = float(re.search(r"(-?\d+\.\d)°", answer).group(1))
    assert abs(shown - tick_at(result, 0.10).angle_deg) < 0.5, answer
    assert abs(shown - 40.0) < 0.5  # the twin starts at 40°


def test_higher_priority_wins_when_both_arrive_the_same_tick(session):
    _, result = session
    agent, zach = sent_at(result, 1.60, "goal_owner_agent"), sent_at(result, 1.60, "zach")
    assert result.sent.index(agent) < result.sent.index(zach)  # the agent's arrived first: priority, not order, wins
    assert any(text.startswith("accepted") for text in replies_to(result, zach))
    assert any(text.startswith("refused") for text in replies_to(result, agent))
    assert tick_at(result, 1.64).skill == "swing" and tick_at(result, 1.64).owner == "zach"


def test_a_lower_priority_request_is_refused_while_zach_owns_the_robot_and_taken_once_free(session):
    _, result = session
    assert any(text.startswith("refused") for text in replies_to(result, sent_at(result, 3.00, "goal_owner_agent")))
    assert any(text.startswith("accepted") for text in replies_to(result, sent_at(result, 4.10, "goal_owner_agent")))


def test_replaying_the_recorded_user_stream_gives_the_same_transcript(session):
    variant, result = session
    recorded = json.loads(json.dumps(common.dump_stream(result.stream)))  # through JSON, as a file would hold it
    replayed = common.replay(frontend_of(variant), common.load_stream(recorded, frontend_of(variant)))
    assert replayed.lines == result.lines


@pytest.mark.parametrize("variant", sorted(VARIANTS))
def test_each_variant_main_prints_a_transcript_in_degrees(variant):
    module = importlib.import_module(f"examples.user_text.{VARIANTS[variant]}")
    printed = io.StringIO()
    with contextlib.redirect_stdout(printed):
        module.main()
    text = printed.getvalue()
    assert text.count("\n") > 30 and "°" in text and "rad" not in text
    assert "refused" in text and "BackendUnavailable" not in text  # the real interface refusal is printed, not raised


@pytest.mark.parametrize("variant", sorted(VARIANTS))
def test_real_hardware_refuses_with_the_same_wiring(variant):
    from robot_msgs.control import BackendUnavailable
    from robot_msgs.std import Header

    system = frontend_of(variant).system(hardware="real")
    with pytest.raises(BackendUnavailable):
        system.update(tick=Header(stamp=0.02))


def test_one_skills_table_drives_cli_slash_and_sdk():
    from examples.user_text import chat, cli, sdk

    verbs = set(common.SKILLS)
    assert set(cli.verbs()) == verbs
    assert set(chat.slash_commands()) == {f"/{verb}" for verb in verbs}
    assert {name for name in verbs if callable(getattr(sdk.Robot, name, None))} == verbs


@pytest.mark.parametrize("variant", sorted(VARIANTS))
def test_chat_reads_piped_stdin(variant):
    from examples.user_text import chat

    piped = io.StringIO("/status\n@guest /swing\nplease go home\n")
    printed = io.StringIO()
    with contextlib.redirect_stdout(printed):
        chat.main(["--variant", str(variant), "--as", "zach"], stdin=piped)
    text = printed.getvalue()
    assert "answer" in text and "refused" in text and "done: home" in text, text


@pytest.mark.parametrize("variant", sorted(VARIANTS))
def test_sdk_and_cli_append_to_the_same_stream(variant):
    from examples.user_text import cli, sdk

    robot = sdk.Robot(variant=variant)
    key = robot.home()
    robot.step(2.0)
    assert any(reply.about == key and reply.text.startswith("done") for reply in robot.replies())
    assert abs(robot.angle_deg) < 1.0
    printed = io.StringIO()
    with contextlib.redirect_stdout(printed):
        cli.main(["--variant", str(variant), "home"])
    assert "done: home" in printed.getvalue()


def test_v2_speaks_robot_msgs_interaction_types_with_teleop_in_si():
    """V2 is the default pick (Zach, 2026-11-29), so its boundary types live in robot_msgs.interaction."""
    import math

    from robot_msgs.interaction import TeleopRequest, TextRequest, UserRequest, UserResponse

    from examples.user_text import v2_request_stream as v2

    assert v2.UserRequest is UserRequest and v2.UserResponse is UserResponse
    driver = common.Driver(v2.FRONTEND)
    driver.say("zach", "/jog 40")
    driver.say("zach", "please go home")
    teleop, text = (next(iter(inputs.values())) for inputs in driver.stream[:2])
    assert isinstance(teleop, TeleopRequest) and isinstance(text, TextRequest)
    assert teleop.text == "/jog 40" and math.isclose(teleop.velocity_of("pendulum"), math.radians(40))
    out = driver.system.update(tick=common.Header(stamp=driver.next_stamp))
    assert all(isinstance(item, UserResponse) for item in out.user_response.items)
    assert {item.request_id for item in out.user_response.items} == {"zach-1", "zach-2"}


def test_v2_a_long_running_request_streams_its_lifecycle_until_done():
    """Zach, 2026-11-29 (feedback fb-e3ddf286): "Ok I like how you can support long running tasks of course via the
    text stream". A request that takes many ticks is answered as a stream, never by blocking: a receipt, then
    accepted, running and done in that order, and the robot keeps answering other requests while it runs."""
    from examples.user_text import v2_request_stream as v2

    driver = common.Driver(v2.FRONTEND)
    home = driver.say("zach", "please go home")  # from 40 deg: takes most of a second on the twin
    driver.run_for(0.2)
    status = driver.say("guest", "/status")  # asked while home is still running
    driver.run_for(1.5)

    lifecycle = [reply for reply in driver.replies if reply.about == home]
    statuses = [reply.text.split(":", 1)[0] for reply in lifecycle]
    assert statuses[:4] == ["received", "accepted", "running", "done"], statuses
    accepted, done = lifecycle[1], lifecycle[3]
    assert done.stamp - accepted.stamp > 0.3, (accepted, done)  # long-running: many ticks between accepted and done

    answers = [reply for reply in driver.replies if reply.about == status]
    assert any(reply.text.startswith("answer") and "home" in reply.text for reply in answers), answers
    assert all(reply.stamp < done.stamp for reply in answers), (answers, done)  # answered while home was running
