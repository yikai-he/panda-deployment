import json
from types import SimpleNamespace

import numpy as np
import pytest

from maintenance import check_l515_table_plane as tabletop


def test_historical_extrinsic_units_and_conventions(tmp_path):
    text = tmp_path / "extrinsic.txt"
    text.write_text("[[0, -1, 0, 200],\n [1, 0, 0, 100],\n [0, 0, 1, -1000]]\n")
    base_from_depth = tabletop.load_extrinsic(text, "mm")
    np.testing.assert_allclose(base_from_depth[:3, 3], [0.2, 0.1, -1])
    color_from_depth = np.eye(4)
    color_from_depth[:3, 3] = [0.04, -0.02, 0.01]
    base_from_color = base_from_depth @ np.linalg.inv(color_from_depth)
    for convention, matrix in (
        ("base-from-depth", base_from_depth),
        ("depth-from-base", np.linalg.inv(base_from_depth)),
        ("base-from-color", base_from_color),
        ("color-from-base", np.linalg.inv(base_from_color)),
    ):
        np.testing.assert_allclose(tabletop.base_from_depth(matrix, convention, color_from_depth),
                                   base_from_depth, atol=1e-12)


@pytest.mark.parametrize("layout", ["whitespace", "csv", "bracketed", "flat-row", "flat-column"])
def test_historical_extrinsic_numeric_txt_layouts(tmp_path, layout):
    matrix = np.eye(4)
    matrix[:3, 3] = [0.125, 0.25, -0.5]
    text = tmp_path / "extrinsic.txt"
    if layout == "whitespace":
        np.savetxt(text, matrix, delimiter="\t")
    elif layout == "csv":
        np.savetxt(text, matrix[:3], delimiter=",", newline="\r\n")
    elif layout == "bracketed":
        text.write_text("\ufeff# Synthetic transform\n\n[\n"
                        + "\n".join(f"  {row.tolist()}, # row" for row in matrix)
                        + "\n]\n", encoding="utf-8")
    elif layout == "flat-row":
        np.savetxt(text, matrix.reshape(1, -1))
    else:
        np.savetxt(text, matrix[:3].reshape(-1, 1))
    np.testing.assert_array_equal(tabletop.load_extrinsic(text, "m"), matrix)


@pytest.mark.parametrize(("contents", "message"), [
    ("# Empty matrix\n", "one numeric 3x4 or 4x4"),
    ("R =\n1 0 0 0\n0 1 0 0\n0 0 1 0\n", "one numeric 3x4 or 4x4"),
    ("1 0 0 0\n0 1 0\n0 0 1 0\n", "one numeric 3x4 or 4x4"),
    ("1 0 0 0\n0 1 0 0\n0 0 1 0\n" * 2, "one numeric 3x4 or 4x4"),
    ("1 0 0 nan\n0 1 0 0\n0 0 1 0\n", "finite"),
    ("1 0 0 0\n0 0 0 0\n0 0 1 0\n", "orthonormal"),
    ("1 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 1 0\n", "bottom row"),
])
def test_historical_extrinsic_rejects_malformed_or_nonrigid_txt(tmp_path, contents, message):
    text = tmp_path / "extrinsic.txt"
    text.write_text(contents, encoding="utf-8")
    with pytest.raises(ValueError, match=message):
        tabletop.load_extrinsic(text, "m")


def test_tabletop_cli_fits_raw_cloud_and_releases_camera(tmp_path, monkeypatch, capsys):
    config = tmp_path / "private.yaml"
    config.write_text("live:\n  camera:\n    camera_model: l515\n    startup_hardware_reset: true\n")
    extrinsic = tmp_path / "extrinsic.txt"
    matrix = np.eye(4)
    matrix[2, 3] = -1
    np.savetxt(extrinsic, matrix)
    original_config, original_matrix = config.read_bytes(), extrinsic.read_bytes()

    x, y = np.meshgrid(np.linspace(0.2, 0.6, 40), np.linspace(-0.2, 0.2, 30))
    noise = np.random.default_rng(42).normal(0, 0.0002, size=x.shape)
    raw = np.stack((x, y, 0.916 + 0.04 * x - 0.03 * y + noise), axis=-1)
    raw[:, 15:25, 2] += 0.30  # Objects outside selected patches.
    raw[4, 4] = 0
    raw[5, 5, 2] = np.nan
    raw[::4, 2, 2] -= 0.08  # Outliers within the ROI for RANSAC to reject.
    events = []

    def factory(options):
        assert options == {"camera_model": "l515", "startup_hardware_reset": True, "serial": "TestA123"}

        def read(timeout):
            assert timeout == 10 and events == ["start"]
            return raw, np.eye(4)

        return SimpleNamespace(start=lambda: events.append("start"), read_raw_depth_cloud=read,
                               stop=lambda: events.append("stop"))

    monkeypatch.setattr(tabletop, "create_camera", factory)
    args = ["--config", str(config), "--serial", "TestA123", "--extrinsic", str(extrinsic),
            "--transform", "base-from-depth", "--translation-unit", "m", "--no-show",
            "--roi", "0", "0", "15", "30", "--roi", "25", "0", "15", "30"]
    assert tabletop.main(args) == 0 and events == ["start", "stop"]
    report = json.loads(capsys.readouterr().out)
    assert report["source_frame"] == "l515_depth_optical_frame"
    assert report["raw_depth_shape"] == [30, 40] and report["valid_depth_points"] == 1198
    plane = report["plane"]
    np.testing.assert_allclose(plane["normal_in_base"], np.array([-0.04, 0.03, 1]) / np.sqrt(1.0025), atol=1e-4)
    assert plane["angle_to_base_xy_deg"] == pytest.approx(np.degrees(np.arctan(0.05)), abs=0.01)
    assert plane["height_at_base_xy_origin_mm"] == pytest.approx(-84, abs=0.1)
    assert plane["valid_roi_points"] == 898 and plane["inlier_points"] == 890
    assert 0.1 < plane["inlier_residual_mm"]["rms"] < 0.3
    assert config.read_bytes() == original_config and extrinsic.read_bytes() == original_matrix


def test_roi_union_and_out_of_bounds():
    mask = tabletop.tabletop_mask((10, 10), [(0, 0, 5, 5), (3, 3, 2, 4)])
    assert mask.sum() == 29
    with pytest.raises(ValueError, match="outside"):
        tabletop.tabletop_mask((10, 10), [(9, 0, 2, 2)])
