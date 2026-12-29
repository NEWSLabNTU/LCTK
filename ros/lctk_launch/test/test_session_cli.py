"""The lctk_session tool: list, check, new.

`check` is the piece that earns its keep -- it answers "why is nothing being
detected" before the run rather than after, without starting a graph.
"""

import yaml
from lctk_launch.session_cli import main

MANIFEST = """
name: rig
data:
  kind: pcap_avi
  dir: $(session-dir)/data
devices:
  lidars:
    top: {}
  cameras:
    front_center: {}
markers:
  calibration_board:
    target_config: $(find-pkg-share lctk_launch)/config/targets/hollow_1000_aruco_4_v1.json5
    detector_config: $(find-pkg-share lctk_launch)/config/board/hollow_1000/velodyne.json5
    pairs:
      - [top, front_center]
sync: { tolerance_ms: 100, queue_size: 100, drop_policy: reject_new }
"""


def make_session(tmp_path, with_data=True, name="rig"):
    directory = tmp_path / name
    directory.mkdir(parents=True)
    (directory / "session.yaml").write_text(MANIFEST, encoding="utf-8")
    if with_data:
        (directory / "data").mkdir()
        (directory / "data" / "lidar.pcap").write_bytes(b"")
        (directory / "data" / "video.avi").write_bytes(b"")
    return directory


def test_check_passes_on_a_complete_session(tmp_path, capsys):
    directory = make_session(tmp_path)
    assert main(["check", str(directory)]) == 0
    assert "top" in capsys.readouterr().out


def test_check_reports_the_derived_topics(tmp_path, capsys):
    directory = make_session(tmp_path)
    main(["check", str(directory)])
    assert "/sensing/lidar/top/pointcloud_raw" in capsys.readouterr().out


def test_check_reports_sensor_frames_as_header_owned_at_runtime(tmp_path, capsys):
    directory = make_session(tmp_path)
    assert main(["check", str(directory)]) == 0
    output = capsys.readouterr().out
    assert output.count("frame: sensor message header at runtime") == 2


def test_check_fails_when_the_data_is_missing(tmp_path, capsys):
    directory = make_session(tmp_path, with_data=False)
    assert main(["check", str(directory)]) != 0
    assert "data" in capsys.readouterr().err.lower()


def test_check_names_the_resolved_path_not_the_substitution(tmp_path, capsys):
    directory = make_session(tmp_path, with_data=False)
    main(["check", str(directory)])
    assert "$(session-dir)" not in capsys.readouterr().err


def test_list_finds_sessions_in_a_given_directory(tmp_path, capsys):
    make_session(tmp_path, name="rig-a")
    make_session(tmp_path, name="rig-b")
    assert main(["list", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert "rig-a" in out and "rig-b" in out


def test_list_ignores_directories_without_a_manifest(tmp_path, capsys):
    make_session(tmp_path, name="rig-a")
    (tmp_path / "not-a-session").mkdir()
    main(["list", str(tmp_path)])
    assert "not-a-session" not in capsys.readouterr().out


def test_new_scaffolds_a_session(tmp_path):
    template = make_session(tmp_path, name="template")
    target = tmp_path / "fresh"
    assert main(["new", str(target), "--from", str(template)]) == 0
    assert (target / "session.yaml").is_file()
    assert (target / "out").is_dir()


def test_new_refuses_to_overwrite(tmp_path, capsys):
    template = make_session(tmp_path, name="template")
    target = make_session(tmp_path, name="existing")
    assert main(["new", str(target), "--from", str(template)]) != 0
    assert "exists" in capsys.readouterr().err.lower()


def test_list_reports_each_session_once_across_overlapping_roots(tmp_path, capsys):
    """`--symlink-install` makes ./sessions/x and <share>/sessions/x the same
    files. Listing both roots must not imply there are two of the session."""
    # Mirror what --symlink-install actually does: a real directory in the share,
    # with the files inside it symlinked back to the source. Symlinking the
    # directory itself would be an easier case than the one that occurs.
    real = make_session(tmp_path, name="rig-a")
    mirror = tmp_path / "share" / "rig-a"
    mirror.mkdir(parents=True)
    (mirror / "session.yaml").symlink_to(real / "session.yaml")

    assert main(["list", str(tmp_path), str(tmp_path / "share")]) == 0

    lines = [ln for ln in capsys.readouterr().out.splitlines() if "rig-a" in ln]
    assert len(lines) == 1, f"listed {len(lines)} times: {lines}"


BAG_MANIFEST = """\
name: field-rig
description: >
  The field rig's recording.
  Second line of the description.

data:
  kind: bag
  # Gitignored field capture -- symlink one in.
  path: $(session-dir)/bag

devices: {}
"""


def make_bag_template(tmp_path, manifest=BAG_MANIFEST):
    """A template whose recording is symlinked in, as every bag session's README says."""
    recording = tmp_path / "recordings" / "capture_1"
    recording.mkdir(parents=True)
    (recording / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")
    (recording / "capture_1_0.mcap").write_bytes(b"\0" * 1024)
    template = tmp_path / "field-rig"
    template.mkdir()
    (template / "session.yaml").write_text(manifest, encoding="utf-8")
    (template / "README.md").write_text("# field-rig\n\nThe template's rig.\n")
    (template / "bbox.json5").write_text("{}\n")
    (template / "bag").symlink_to(recording, target_is_directory=True)
    (template / "out").mkdir()
    (template / "out" / "detections.json").write_text("{}\n")
    return template


def test_new_does_not_copy_a_symlinked_recording(tmp_path, capsys):
    template = make_bag_template(tmp_path)
    target = tmp_path / "mine"
    assert main(["new", str(target), "--from", str(template)]) == 0
    assert not (target / "bag").exists()
    assert not (target / "bag").is_symlink()
    out = capsys.readouterr().out
    assert "left out: bag" in out
    assert "data.path" in out


def test_new_does_not_copy_a_recording_inside_the_session(tmp_path, capsys):
    template = make_session(tmp_path, name="template")
    target = tmp_path / "fresh"
    assert main(["new", str(target), "--from", str(template)]) == 0
    assert not (target / "data").exists()
    assert "data.dir" in capsys.readouterr().out


def test_new_skips_any_symlinked_directory(tmp_path, capsys):
    template = make_bag_template(tmp_path)
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    (template / "extra").symlink_to(elsewhere, target_is_directory=True)
    target = tmp_path / "mine"
    assert main(["new", str(target), "--from", str(template)]) == 0
    assert not (target / "extra").exists()
    assert "left out: extra" in capsys.readouterr().out


def test_new_copies_session_files_but_not_results(tmp_path):
    template = make_bag_template(tmp_path)
    target = tmp_path / "mine"
    assert main(["new", str(target), "--from", str(template)]) == 0
    assert (target / "bbox.json5").is_file()
    assert (target / "out").is_dir()
    assert not any((target / "out").iterdir())


def test_new_copies_a_symlinked_file_as_a_file(tmp_path):
    """`--symlink-install` shares symlink every file back to the source; the copy
    must own its files, or editing it would edit the shipped session."""
    template = make_bag_template(tmp_path)
    real = tmp_path / "real_bbox.json5"
    real.write_text("{ real: true }\n")
    (template / "bbox.json5").unlink()
    (template / "bbox.json5").symlink_to(real)
    target = tmp_path / "mine"
    assert main(["new", str(target), "--from", str(template)]) == 0
    assert not (target / "bbox.json5").is_symlink()
    assert (target / "bbox.json5").read_text() == "{ real: true }\n"


def test_new_writes_its_own_readme(tmp_path):
    template = make_bag_template(tmp_path)
    target = tmp_path / "mine"
    assert main(["new", str(target), "--from", str(template)]) == 0
    readme = (target / "README.md").read_text()
    assert "The template's rig" not in readme
    assert "field-rig" in readme


def test_new_renames_the_session_and_marks_the_description(tmp_path):
    template = make_bag_template(tmp_path)
    target = tmp_path / "mine"
    assert main(["new", str(target), "--from", str(template)]) == 0
    text = (target / "session.yaml").read_text()
    manifest = yaml.safe_load(text)
    assert manifest["name"] == "mine"
    assert manifest["description"].startswith("(Copied from template field-rig")
    assert "The field rig's recording." in manifest["description"]
    # A text edit, not a YAML round trip: the template's comments survive.
    assert "# Gitignored field capture -- symlink one in." in text


def test_new_marks_an_inline_description(tmp_path):
    manifest = BAG_MANIFEST.replace(
        "description: >\n  The field rig's recording.\n  Second line of the description.\n",
        "description: 'Lab: one placement'\n",
    )
    template = make_bag_template(tmp_path, manifest)
    target = tmp_path / "mine"
    assert main(["new", str(target), "--from", str(template)]) == 0
    loaded = yaml.safe_load((target / "session.yaml").read_text())
    assert loaded["name"] == "mine"
    assert loaded["description"].startswith("(Copied from template field-rig")
    assert "Lab: one placement" in loaded["description"]


def test_new_adds_a_name_when_the_template_has_none(tmp_path):
    template = make_bag_template(
        tmp_path, BAG_MANIFEST.replace("name: field-rig\n", "")
    )
    target = tmp_path / "mine"
    assert main(["new", str(target), "--from", str(template)]) == 0
    assert yaml.safe_load((target / "session.yaml").read_text())["name"] == "mine"


def _list_row(out, name):
    rows = [ln for ln in out.splitlines() if ln.split() and ln.split()[0] == name]
    assert len(rows) == 1, out
    return rows[0].split()


def test_list_shows_kind_presence_and_description(tmp_path, capsys):
    make_session(tmp_path, name="rig-a")
    make_session(tmp_path, name="rig-b", with_data=False)
    make_bag_template(tmp_path)
    assert main(["list", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert _list_row(out, "rig-a")[1:3] == ["pcap_avi", "present"]
    assert _list_row(out, "rig-b")[1:3] == ["pcap_avi", "missing"]
    row = _list_row(out, "field-rig")
    assert row[1:3] == ["bag", "present"]
    assert (
        " ".join(row[3:])
        == "The field rig's recording. Second line of the description."
    )


def test_list_reports_a_bag_without_metadata_as_missing(tmp_path, capsys):
    template = make_bag_template(tmp_path)
    (template / "bag" / "metadata.yaml").unlink()
    main(["list", str(tmp_path)])
    assert _list_row(capsys.readouterr().out, "field-rig")[1:3] == ["bag", "missing"]


def test_list_shows_live_and_dataless_sessions(tmp_path, capsys):
    for name, data in (("live-rig", "data: { kind: live }\n"), ("plain", "")):
        directory = tmp_path / name
        directory.mkdir()
        (directory / "session.yaml").write_text(
            f"name: {name}\ndescription: A {name}.\n{data}"
        )
    main(["list", str(tmp_path)])
    out = capsys.readouterr().out
    assert _list_row(out, "live-rig")[1:3] == ["live", "-"]
    assert _list_row(out, "plain")[1:3] == ["none", "-"]


def test_list_survives_a_broken_manifest(tmp_path, capsys):
    make_session(tmp_path, name="rig-a")
    broken = tmp_path / "broken"
    broken.mkdir()
    (broken / "session.yaml").write_text("name: [unclosed\n")
    assert main(["list", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert "rig-a" in out
    assert "unreadable manifest" in out


def test_list_fits_a_120_column_terminal(tmp_path, capsys):
    directory = tmp_path / "wordy"
    directory.mkdir()
    (directory / "session.yaml").write_text(
        "name: wordy\ndescription: " + "word " * 60 + "\ndata: { kind: live }\n"
    )
    main(["list", str(tmp_path)])
    assert all(len(line) <= 120 for line in capsys.readouterr().out.splitlines())


def test_check_reports_markers_targets_and_pairs(tmp_path, capsys):
    directory = make_session(tmp_path)
    assert main(["check", str(directory)]) == 0
    out = capsys.readouterr().out
    assert (
        "marker calibration_board: target hollow_1000_aruco_4_v1.json5 "
        "(hollow_1000_aruco_4 rev 1" in out
    )
    assert "pair top <-> front_center" in out
    assert "constellation" not in out
    assert "warning" not in out


def test_check_warns_about_a_device_in_no_pair(tmp_path, capsys):
    directory = make_session(tmp_path)
    manifest = directory / "session.yaml"
    manifest.write_text(
        manifest.read_text().replace(
            "front_center: {}", "front_center: {}\n    rear: {}"
        )
    )
    assert main(["check", str(directory)]) == 0
    out = capsys.readouterr().out
    assert "warning: rear is in no pair" in out
    assert "warning: front_center" not in out


def test_check_reports_constellation_settings(tmp_path, capsys):
    directory = make_session(tmp_path)
    manifest = directory / "session.yaml"
    manifest.write_text(
        manifest.read_text()
        + "constellation:\n"
        + "  reference: front_center\n"
        + "  output_dir: $(session-dir)/out/constellation\n"
        + "  solve_period_s: 5\n"
    )
    assert main(["check", str(directory)]) == 0
    out = capsys.readouterr().out
    assert "reference:   front_center" in out
    assert f"output_dir:  {directory.resolve()}/out/constellation" in out
    assert "solve every: 5 s" in out
    assert "graph:       front_center, top" in out


def test_check_names_the_default_constellation_reference(tmp_path, capsys):
    directory = make_session(tmp_path)
    manifest = directory / "session.yaml"
    manifest.write_text(manifest.read_text() + "constellation: {}\n")
    assert main(["check", str(directory)]) == 0
    out = capsys.readouterr().out
    assert "reference:   front_center (unset; the first sensor by name)" in out
    assert "constellation_out (unset" in out


def test_check_warns_when_the_constellation_reference_is_not_in_the_graph(
    tmp_path, capsys
):
    directory = make_session(tmp_path)
    manifest = directory / "session.yaml"
    manifest.write_text(
        manifest.read_text().replace(
            "front_center: {}", "front_center: {}\n    rear: {}"
        )
        + "constellation: { reference: rear }\n"
    )
    assert main(["check", str(directory)]) == 0
    out = capsys.readouterr().out
    assert "graph:       front_center, top" in out
    assert "warning: constellation.reference rear has no detector" in out
