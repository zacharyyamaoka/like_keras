"""What a refused wiring call says is the fix for THAT call (found while wiring the use cases, 2026-12-02).

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_wiring_messages.py
"""

from __future__ import annotations

import pytest

import like_keras as lk
from examples.usecases import pick_loop


def test_an_exposed_name_that_is_taken_says_how_to_expose_it_under_another():
    """A part named camera with an output named camera is the natural thing to write; the clash came from expose(),
    and the message told the author to rename an add()."""
    s = lk.System("hw")
    camera = s.add(pick_loop.Camera(), "frame")  # the child is called `frame`, and so is its output
    with pytest.raises(ValueError) as refused:
        s.expose(camera.frame)
    text = str(refused.value)
    assert "hw.frame is taken" in text
    assert "expose(" in text and "add(component" not in text, text


def test_a_child_name_that_is_taken_still_says_how_to_add_it_under_another():
    s = lk.System("hw")
    s.add(pick_loop.Camera(), "camera")
    with pytest.raises(ValueError, match=r'add\(component, "camera_2"\)'):
        s.add(pick_loop.Camera(), "camera")
