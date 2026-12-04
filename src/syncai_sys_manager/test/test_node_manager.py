from syncai_sys_manager.managers.node_manager import windows_for_model

WINDOWS = [
    {"name": "bringup", "panes": []},
    {"name": "camera_feeder", "models": ["g23"], "panes": []},
]


def test_window_without_models_runs_on_every_model():
    assert [w["name"] for w in windows_for_model(WINDOWS, "m20")] == ["bringup"]


def test_window_with_models_runs_on_listed_model():
    names = [w["name"] for w in windows_for_model(WINDOWS, "g23")]
    assert names == ["bringup", "camera_feeder"]
