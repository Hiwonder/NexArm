from pathlib import Path
from types import SimpleNamespace

import yaml


APP_SRC = Path(__file__).resolve().parents[1]


def test_scene3_object_sorting_keeps_only_scene3_pick_and_direct_place():
    source_path = APP_SRC / "app" / "scene3_object_sorting.py"

    assert source_path.exists()
    text = source_path.read_text(encoding="utf-8")

    assert "SCENE_ID = scene_play_registry.SCENE3_ID" in text
    assert "def get_object_pixel_position" in text
    assert "def detect_apriltags" in text
    assert "def calculate_pick_grasp_yaw" in text
    assert "def transport_thread" in text
    assert "def _scene3_direct_place" in text
    assert "self._scene3_direct_place(target[0], claw_hold)" in text

    assert "scene4_runtime" not in text
    assert "sorting_coordinator" not in text
    assert "ArmFullState" not in text
    assert "depth_image" not in text


def test_scene3_object_sorting_has_console_and_launch_entry_points():
    setup_text = (APP_SRC / "setup.py").read_text(encoding="utf-8")
    launch_path = APP_SRC / "launch" / "scene3_object_sorting.launch.py"

    assert (
        "scene3_object_sorting = app.scene3_object_sorting:main"
        in setup_text
    )
    assert launch_path.exists()
    launch_text = launch_path.read_text(encoding="utf-8")
    assert "executable='scene3_object_sorting'" in launch_text
    assert "scene3_waste_classification.yaml" in launch_text


class _Logger:
    def info(self, message):
        pass

    def warning(self, message):
        pass

    def error(self, message):
        pass


def test_scene3_config_loader_ignores_current_scene(tmp_path):
    from app.scene3_object_sorting import Scene3ObjectSortingNode

    scene_path = tmp_path / "calibration_scene.yaml"
    play_path = tmp_path / "scene3_play.yaml"
    scene_path.write_text(
        yaml.safe_dump(
            {
                "current_scene": "scene_4",
                "scenes": {
                    "scene_3": {"home_pose": {"x": 123.0}},
                    "scene_4": {"home_pose": {"x": 999.0}},
                },
            }
        ),
        encoding="utf-8",
    )
    play_path.write_text(
        yaml.safe_dump(
            {
                "place_targets": {"yellow": [-0.04, 0.23, 0.08]},
                "place_pitch": {"yellow": -65.0},
            }
        ),
        encoding="utf-8",
    )
    node = SimpleNamespace(
        scene_config_path=str(scene_path),
        play_config_path=str(play_path),
        get_logger=lambda: _Logger(),
    )

    config = Scene3ObjectSortingNode._load_scene3_config(node)

    assert config["home_pose"]["x"] == 123.0
    assert config["place_targets"]["yellow"] == [-0.04, 0.23, 0.08]
    assert config["place_pitch"]["yellow"] == -65.0


def test_scene3_direct_place_moves_releases_and_lifts(monkeypatch):
    from app import scene3_object_sorting as module

    calls = []
    scene_config = {
        "place_targets": {"yellow": [-0.04, 0.23, 0.08]},
        "place_pitch": {"yellow": -65.0},
    }
    node = SimpleNamespace(
        get_logger=lambda: _Logger(),
        _load_scene3_config=lambda: scene_config,
        publish_arm=lambda *args: calls.append(args),
    )
    monkeypatch.setattr(module.pick_and_place, "stop", False)
    monkeypatch.setattr(module.time, "sleep", lambda _seconds: None)

    result = module.Scene3ObjectSortingNode._scene3_direct_place(
        node,
        "yellow",
        0.0,
    )

    assert result is True
    assert calls[0] == (-40.0, 230.0, 80.0, -65.0, 0.0, 0.0, 1500)
    assert calls[1][5] == module.pick_and_place.CLAW_OPEN
    assert calls[2][2] == 130.0
