"""Stand-in view callables for tests/test_recorder_advertise.py (A87): what robot_component_viz's `recorder_views` /
`recorder_layouts` are, with no view package. like_keras never imports these; the CLI resolves them by name."""

from __future__ import annotations


def layouts(graph):
    """{component short name: a layout document}, one per component, as robot_component_viz.foxglove.recorder_layouts."""
    return {graph.short(leaf): {"configById": {}, "layout": None, "component": leaf} for leaf in graph.components
            if leaf != "outside"}


def views(graph):
    """One rerun Tabs per component, named as robot_component_viz names them ("<short> (<type>)")."""
    import rerun.blueprint as rrb

    return [rrb.Tabs(rrb.TextLogView(origin=f"/components/{graph.short(leaf)}/log", name="Logs"),
                     name=f"{graph.short(leaf)} (Echo)") for leaf in graph.components if leaf != "outside"]
