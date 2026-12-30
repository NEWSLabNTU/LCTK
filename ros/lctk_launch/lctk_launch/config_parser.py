"""
Configuration parser for multi-sensor calibration pipeline.

Parses YAML configuration files describing devices, markers, and calibration
relationships, then derives the required nodes and their connections.

Calibration pairs are defined within marker definitions via `pairs` keys.
The planner computes a spanning tree for TF broadcasting and identifies
validation edges.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, fields
from enum import Enum
from pathlib import Path

import yaml
from lctk_target import TargetIdentity, load_target

from lctk_launch import board_identity
from lctk_launch.calibration_planner import CalibrationPlan, compute_plan, format_plan
from lctk_launch.session import (
    DataSource,
    SessionError,
    derived_camera_topics,
    derived_lidar_topics,
    parse_data,
    pcap_avi_frame_ids,
    reject_unknown_keys,
    resolve_config_path,
    verify_bag_topics,
)
from lctk_launch.transport import (
    BEST_EFFORT,
    bag_offered_reliability,
    parse_reliability,
    resolve_reliability,
)

# Detector tuning used when a marker does not name its own. The node itself has no hidden
# defaults; this is the launch layer supplying the shipped file so pre-existing configs, which
# predate the aruco_detector_config key, keep working.
DEFAULT_ARUCO_DETECTOR_CONFIG = (
    "$(find-pkg-share lctk_launch)/config/aruco/aruco_detector.json5"
)

# The only two drop policies Conflux's DetectionPairSource accepts.
VALID_SYNC_DROP_POLICIES = ("reject_new", "drop_oldest")

# Every key each manifest section accepts. `session.py` refuses an unknown key
# under `data:` and has since sessions existed; these do the same for the rest of
# the file, so one manifest has one strictness rather than two.
#
# Retired keys are deliberately absent. They are checked first, by name, with an
# error saying what replaced them -- reaching the generic "unknown key" message
# would lose that.
#
# `name` and `description` are read by nothing. They are kept because every
# shipped manifest carries them and they are what an operator reads first; a
# section can be documentation without being configuration.
_TOP_LEVEL_KEYS = {
    "name",
    "description",
    "solver_mode",
    "qos",
    "data",
    "devices",
    "markers",
    "sync",
    "assisted",
    "constellation",
    "reference_frame",
}
_DEVICES_KEYS = {"lidars", "cameras"}

# Every solver policy a run can use. A session may state one as `solver_mode:`;
# the command line overrides it (#159).
SOLVER_MODES = ("continuous", "manual", "assisted", "constellation")
_LIDAR_DEVICE_KEYS = {
    "pointcloud_topic",
    "detector_config",
    "bbox_config",
    "qos",
    "profile",
    "angular_resolution_deg",
    "accumulate_clouds",
}
_CAMERA_DEVICE_KEYS = {"image_topic", "qos", "transport", "max_rate_hz"}
_MARKER_KEYS = {
    "target_config",
    "detector_config",
    "bbox_config",
    "aruco_detector_config",
    "pairs",
}
_SYNC_KEYS = {"tolerance_ms", "queue_size", "drop_policy"}


def resolve_package_path(path: str, session_dir: Path | None = None) -> str:
    """
    Resolve path substitutions: $(find-pkg-share package_name) and $(session-dir).

    Kept for its existing call sites; the rules themselves live in `session.py`,
    which is ROS-free so they can be tested without a graph.

    Args:
        path: Path string that may contain $(find-pkg-share ...) or
            $(session-dir) substitutions
        session_dir: Directory the config was loaded from, which $(session-dir)
            expands to. `None` means the caller has no session context, and a
            path using $(session-dir) is then refused rather than guessed at.

    Returns:
        Resolved absolute path string
    """
    return resolve_config_path(path, session_dir)


class DeviceType(Enum):
    LIDAR = "lidar"
    CAMERA = "camera"


@dataclass
class LidarDevice:
    """LiDAR sensor device configuration."""

    name: str
    pointcloud_topic: str
    detector_config_override: str | None = None
    bbox_config_override: str | None = None  # Per-lidar bbox_config, overrides marker's
    # Reliability this device's topic is subscribed with. Holds the manifest's
    # stated value (or None) until `_resolve_transport` replaces it with the
    # resolved one; see lctk_launch/transport.py for the three rules.
    qos: str | None = None
    # Angular resolution (horizontal, vertical) in degrees, from `profile` or
    # `angular_resolution_deg`; None when the manifest names neither.
    resolution_deg: tuple[float, float] | None = None
    # Merge this many consecutive clouds before each fit: for non-repeating scanners
    # that cover the board only over several clouds. 1 fits each cloud alone.
    accumulate_clouds: int = 1


def _positive_int(value, what: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value < 1:
        raise ValueError(f"{what} must be a positive integer, got {value!r}")
    return value


def base_image_topic(topic: str) -> str:
    """The image_transport base of a topic: `<base>/compressed` -> `<base>`."""
    return topic.removesuffix("/compressed")


@dataclass
class CameraDevice:
    """Camera sensor device configuration."""

    name: str
    image_topic: str
    qos: str | None = None
    # "raw" (sensor_msgs/Image) or "compressed" (sensor_msgs/CompressedImage, the
    # topic being `<base>/compressed`). Cameras on another host should stream
    # compressed: raw images do not fit through 1 GbE for more than a camera or two.
    transport: str = "raw"
    # Process at most this many frames per second of header time; 0 = every frame.
    # Slow board motion makes 5-10 Hz enough, and decoding is the cost that grows
    # with the number of cameras.
    max_rate_hz: float = 0.0


@dataclass
class Marker:
    """Calibration marker configuration."""

    name: str
    # Target Definition and detector tuning are the sole contract.
    target_config: str
    target_identity: TargetIdentity
    detector_config: str
    bbox_config: str | None = None  # Path to bounding box filter config (optional)
    # Path to ArUco *detector* tuning (corner refinement, adaptive threshold). Optional:
    # falls back to DEFAULT_ARUCO_DETECTOR_CONFIG, so existing configs keep working.
    aruco_detector_config: str | None = None


@dataclass
class CalibrationPair:
    """A pair of devices to be calibrated together."""

    device1: str
    device2: str
    marker: str


@dataclass(frozen=True)
class SyncSettings:
    """Conflux synchronizer window/buffer settings.

    These are a physical judgement about the scene -- how far the
    calibration target can move between a camera frame and a LiDAR sweep --
    not something derivable from whether the data is live or recorded. They
    used to be silently derived from the launch `mode` argument; they are
    now required, explicit config, read from the `sync:` section.
    """

    tolerance_ms: float
    queue_size: int
    drop_policy: str


@dataclass
class AssistedSettings:
    """Tuning for `solver_mode=assisted`, from the optional `assisted:` section.

    Unlike `sync:`, this section is optional. `continuous` and `manual` read
    none of it, so refusing a config that omits it would break both modes for
    a setting neither uses. The defaults here are the node's own.
    """

    stability_window_s: float = 1.0
    stability_max_translation_m: float = 0.005
    stability_max_rotation_deg: float = 0.5
    stability_cooldown_s: float = 1.0
    novelty_position_tol_m: float = 0.05
    novelty_orientation_tol_deg: float = 5.0
    review_bind_host: str = "127.0.0.1"
    review_port: int = 8080
    review_jpeg_quality: int = 80
    review_max_previews: int = 64
    review_evidence_seconds: float = 1.0
    review_archive_path: str = ""
    export_autoware_target: str = ""
    export_camera_frame: str = ""
    export_lidar_frame: str = ""


@dataclass(frozen=True)
class ConstellationSettings:
    """Tuning for `solver_mode=constellation`, from the optional `constellation:` section.

    Optional for the same reason `assisted:` is: the other solver modes read none of
    it. `reference` names the sensor the others are expressed in (default: the first
    sensor by name); `output_dir` receives the solution, exports and every recorded
    observation.
    """

    reference: str = ""
    output_dir: str = ""
    solve_period_s: float = 10.0
    min_observations: int = 50
    # Once no observation has arrived for this long (a recording ended, the board
    # left every view), the solver runs its final solve and says so (#156).
    final_after_idle_s: float = 10.0
    # Review page (phase 4). 0 turns it off. Unauthenticated: it binds 127.0.0.1
    # unless review_bind_host says otherwise.
    review_port: int = 8090
    review_bind_host: str = "127.0.0.1"
    # Where the solved tree is published. `lctk` moves it off /tf_static on a live
    # stack, whose own sensor-kit TF it must not compete with (#166).
    tf_topic: str = "/tf_static"


@dataclass
class LidarBoardDetectorNode:
    """Configuration for a lidar_board_detector node instance."""

    node_name: str
    namespace: str
    lidar_name: str
    marker_name: str
    pointcloud_topic: str
    target_config: str
    target_identity: TargetIdentity
    detector_config: str
    bbox_config: str | None
    output_topic: str  # Detection output topic
    # Reliability for this node's ONE sensor subscription (the point cloud).
    # Its detection publisher is not covered: that topic is LCTK's on both
    # ends, so the nodes pin it rather than take it from a session.
    use_best_effort_qos: bool = True
    accumulate_clouds: int = 1


@dataclass
class ArucoLocatorNode:
    """Configuration for an aruco_locator_node instance."""

    node_name: str
    namespace: str
    camera_name: str
    image_topic: str
    target_config: str
    target_identity: TargetIdentity
    aruco_detector_config: str
    output_topic: str  # Detection output topic
    # Reliability for this node's sensor subscriptions -- the image and the
    # camera_info derived from it, which share one camera and so one answer.
    use_best_effort_qos: bool = True
    transport: str = "raw"
    max_rate_hz: float = 0.0


@dataclass
class LidarCameraSolverNode:
    """Configuration for an extrinsic_solver (lidar-camera) node instance."""

    node_name: str
    namespace: str
    lidar_name: str
    camera_name: str
    marker_name: str
    board_detections_topic: str
    aruco_detections_topic: str
    camera_topic: str  # For camera_info derivation
    target_config: str
    target_identity: TargetIdentity
    output_topic: str
    # Reliability for the camera_info this node reads, and for the review
    # preview frame in assisted mode. Its detection subscriptions are LCTK's
    # own topics and are pinned in the node.
    use_best_effort_qos: bool = True


@dataclass
class LidarLidarSolverNode:
    """Configuration for a lidar_to_lidar_solver node instance."""

    node_name: str
    namespace: str
    lidar1_name: str
    lidar2_name: str
    marker_name: str
    lidar1_detections_topic: str
    lidar2_detections_topic: str
    output_topic: str


@dataclass
class PipelineConfig:
    """Complete pipeline configuration derived from user config."""

    lidar_board_detectors: list[LidarBoardDetectorNode] = field(default_factory=list)
    aruco_locators: list[ArucoLocatorNode] = field(default_factory=list)
    lidar_camera_solvers: list[LidarCameraSolverNode] = field(default_factory=list)
    lidar_lidar_solvers: list[LidarLidarSolverNode] = field(default_factory=list)
    lidars: dict[str, LidarDevice] = field(default_factory=dict)
    cameras: dict[str, CameraDevice] = field(default_factory=dict)
    calibration_plan: CalibrationPlan | None = None  # Set by planner
    calibration_plan_text: str | None = None  # Formatted ASCII plan for display
    sync: SyncSettings | None = None  # Set by _parse_sync; required, never left None
    assisted: AssistedSettings = field(
        default_factory=AssistedSettings
    )  # Optional `assisted:` section
    constellation: ConstellationSettings = field(
        default_factory=ConstellationSettings
    )  # Optional `constellation:` section
    # Every pair of distinct targets LiDARs observe, with what tells them apart.
    target_pairs: list = field(default_factory=list)
    # Optional `data:` section. `None` means the config is a plain calibration
    # config rather than a session manifest -- it says nothing about where the
    # data comes from, so LCTK starts nothing and every device states its topic,
    # exactly as before sessions existed.
    data: DataSource | None = None
    # The manifest this was parsed from, recorded in a result's provenance.
    manifest_path: str | None = None
    # Optional top-level `solver_mode:`; `None` means the session states none.
    solver_mode: str | None = None


class CalibrationConfigParser:
    """
    Parser for multi-sensor calibration configuration files.

    Reads a YAML configuration describing devices, markers, and calibration
    pairs, then derives the complete pipeline of nodes needed.
    """

    def __init__(self, config_path: str):
        self.config_path = Path(config_path)
        # The directory `$(session-dir)` expands to. Anchoring on the config file
        # itself, not the working directory, is what lets a session directory be
        # copied anywhere and still resolve its own files.
        self._session_dir = self.config_path.resolve().parent
        self._data: DataSource | None = None
        self.lidars: dict[str, LidarDevice] = {}
        self.cameras: dict[str, CameraDevice] = {}
        self.markers: dict[str, Marker] = {}
        self.calibration_pairs: list[CalibrationPair] = []
        self._reference_frame: str | None = None
        self._sync: SyncSettings | None = None
        self._assisted = AssistedSettings()
        self._constellation = ConstellationSettings()
        # Session-wide reliability default. `None` means nothing was stated, so
        # each device falls through to what its recording offers.
        self._default_qos: str | None = None

    def parse(self) -> PipelineConfig:
        """Parse configuration file and derive pipeline configuration."""
        with open(self.config_path) as f:
            raw_config = yaml.safe_load(f)

        if not isinstance(raw_config, dict):
            raise SessionError(
                f"{self.config_path} does not contain a YAML mapping; "
                "a manifest is a mapping of sections."
            )
        reject_unknown_keys("the manifest", raw_config, _TOP_LEVEL_KEYS)
        self._solver_mode = raw_config.get("solver_mode")
        if self._solver_mode is not None and self._solver_mode not in SOLVER_MODES:
            raise ValueError(
                f"solver_mode {self._solver_mode!r} is not one of "
                f"{', '.join(SOLVER_MODES)}"
            )

        # Read `data:` before the devices, because it decides how a device's
        # topic is obtained: derived under `pcap_avi`, stated under `bag`/`live`.
        # (The plan sketched this next to `_parse_sync`, which runs after the
        # devices are already built -- too late to govern them.)
        raw_data = raw_config.get("data")
        if raw_data is not None:
            self._data = parse_data(raw_data, self._session_dir)

        # A session-wide default, overridden per device. Read before the
        # devices so `_stated_qos` can fall back to it.
        raw_qos = raw_config.get("qos")
        if raw_qos is not None:
            self._default_qos = parse_reliability(raw_qos, "the session")

        self._parse_devices(raw_config.get("devices", {}))
        if (
            self._data is not None
            and self._data.kind == "pcap_avi"
            and len(self.lidars) == 1
            and len(self.cameras) == 1
        ):
            pcap_avi_frame_ids(next(iter(self.lidars)), next(iter(self.cameras)))
        self._verify_data_topics()
        self._resolve_transport()

        markers_config = raw_config.get("markers", {})
        self._parse_markers(markers_config)
        self._parse_marker_pairs(markers_config)
        self.target_pairs = board_identity.check(
            {
                name: m.target_identity.semantic_sha256
                for name, m in self.markers.items()
            },
            {
                m.target_identity.semantic_sha256: load_target(m.target_config)
                for m in self.markers.values()
            },
            {
                pair.marker
                for pair in self.calibration_pairs
                if pair.device1 in self.lidars or pair.device2 in self.lidars
            },
            len(self.lidars),
        )

        self._parse_sync(raw_config.get("sync"))
        self._parse_assisted(raw_config.get("assisted"))
        self._parse_constellation(raw_config.get("constellation"))

        self._reference_frame = raw_config.get("reference_frame")
        if self._reference_frame is None:
            # Default to first lidar
            if self.lidars:
                self._reference_frame = next(iter(self.lidars))
            else:
                raise ValueError(
                    "reference_frame must be specified when no lidars are defined"
                )

        self._validate()

        pipeline = self._derive_pipeline()
        self._run_planner(pipeline)

        return pipeline

    def _parse_marker_pairs(self, markers_config: dict) -> None:
        """Extract calibration pairs from marker definitions (new format)."""
        # M-10: de-duplicate pairs. Board detectors and aruco locators are keyed
        # by a set, but solver nodes are generated per pair, so a repeated pair
        # would create two nodes with identical name and namespace (a ROS name
        # collision). Skip pairs already seen (order-independent, per marker).
        seen: set = set()
        for marker_name, config in markers_config.items():
            for pair in config.get("pairs", []):
                if len(pair) != 2:
                    raise ValueError(
                        f"Marker {marker_name}: each pair must have exactly "
                        f"2 devices, got {len(pair)}: {pair}"
                    )
                key = (frozenset(pair), marker_name)
                if key in seen:
                    continue
                seen.add(key)
                self.calibration_pairs.append(
                    CalibrationPair(
                        device1=pair[0],
                        device2=pair[1],
                        marker=marker_name,
                    )
                )

    def _parse_assisted(self, assisted_config: dict | None) -> None:
        """Parse the optional `assisted:` section.

        Absent means "use the node's defaults", which is right because the two
        older solver modes never read any of it. An *unknown key* is still an
        error: silently ignoring a misspelled tuning parameter would leave the
        operator adjusting a value that never reaches the node.
        """
        if assisted_config is None:
            return
        if not isinstance(assisted_config, dict):
            # Deliberately ValueError, not the TypeError TRY004 prefers: every
            # config-shape complaint in this parser is a ValueError, and that is
            # what callers and tests catch. A lone TypeError would escape them.
            raise ValueError(  # noqa: TRY004
                f"'assisted' section must be a mapping, got "
                f"{type(assisted_config).__name__}"
            )
        if "stability_window_frames" in assisted_config:
            raise ValueError(
                "The 'assisted' section sets retired schema key "
                "'stability_window_frames'. The stillness window is now a "
                "duration: replace it with 'stability_window_s' (seconds, "
                "default 1.0). There is no automatic translation, and the "
                "frame count is not divisible by a frame rate: detection "
                "pairs arrive irregularly, so on the one recording this was "
                "measured against a ten-pair window spanned anywhere from "
                "0.48 s to 19.42 s. Choosing the duration the board must "
                "hold is the operator's call, the same reason a saved "
                "detection archive is not migrated automatically (see "
                "lidar_to_camera_solver/detection_format.py)."
            )
        known = {f.name for f in fields(AssistedSettings)}
        unknown = set(assisted_config) - known
        if unknown:
            raise ValueError(
                f"Unknown key(s) in the 'assisted' section: "
                f"{', '.join(sorted(unknown))}. Known keys: "
                f"{', '.join(sorted(known))}"
            )
        # The path-valued keys go through the same substitution every other path
        # in a manifest does. Without this they reach the node as the literal
        # string "$(session-dir)/out/detections.json", and the export button
        # writes into a directory named `$(session-dir)` -- a failure that only
        # shows up at the moment an operator tries to keep their capture.
        resolved = dict(assisted_config)
        for key in ("review_archive_path", "export_autoware_target"):
            value = resolved.get(key)
            if value:
                resolved[key] = resolve_config_path(str(value), self._session_dir)
        self._assisted = AssistedSettings(**resolved)

    def _parse_constellation(self, section: dict | None) -> None:
        """Parse the optional `constellation:` section (unknown keys are refused)."""
        if section is None:
            return
        if not isinstance(section, dict):
            raise ValueError(  # noqa: TRY004 -- every shape complaint here is a ValueError
                f"'constellation' section must be a mapping, got {type(section).__name__}"
            )
        known = {f.name for f in fields(ConstellationSettings)}
        unknown = set(section) - known
        if unknown:
            raise ValueError(
                f"Unknown key(s) in the 'constellation' section: {', '.join(sorted(unknown))}. "
                f"Known keys: {', '.join(sorted(known))}"
            )
        resolved = dict(section)
        if resolved.get("output_dir"):
            resolved["output_dir"] = resolve_config_path(
                str(resolved["output_dir"]), self._session_dir
            )
        reference = resolved.get("reference")
        if reference and reference not in self.lidars and reference not in self.cameras:
            raise ValueError(
                f"constellation.reference {reference!r} is not a device in this session "
                f"(lidars: {sorted(self.lidars)}, cameras: {sorted(self.cameras)})"
            )
        if float(resolved.get("solve_period_s", 10.0)) <= 0:
            raise ValueError("constellation.solve_period_s must be > 0")
        if float(resolved.get("final_after_idle_s", 10.0)) <= 0:
            raise ValueError("constellation.final_after_idle_s must be > 0")
        tf_topic = resolved.get("tf_topic", "/tf_static")
        if not isinstance(tf_topic, str) or not tf_topic.startswith("/"):
            raise ValueError("constellation.tf_topic must be an absolute topic name")
        self._constellation = ConstellationSettings(**resolved)

    def _parse_sync(self, sync_config: dict | None) -> None:
        """Parse and validate the required `sync:` section.

        The synchronizer window, buffer size and drop policy are a physical
        judgement about the scene -- how far the calibration target can move
        between a camera frame and a LiDAR sweep -- not something derivable
        from whether the data is live or recorded. This section is therefore
        required, with no fallback: a config missing it is refused here rather
        than silently defaulting. (Transport reliability, which used to travel
        with it under the `mode` argument, is now resolved per device by
        `lctk_launch.transport`.)
        """
        if sync_config is None:
            raise ValueError(
                "Missing required 'sync' section (tolerance_ms, queue_size, "
                "drop_policy). The synchronizer window is a physical "
                "judgement about the scene and must be stated explicitly in "
                "the config; nothing derives it for you."
            )

        reject_unknown_keys("sync", sync_config, _SYNC_KEYS)

        missing = [key for key in sorted(_SYNC_KEYS) if key not in sync_config]
        if missing:
            raise ValueError(
                f"'sync' section is missing required key(s): {', '.join(missing)}"
            )

        self._sync = SyncSettings(
            tolerance_ms=self._parse_sync_tolerance_ms(sync_config["tolerance_ms"]),
            queue_size=self._parse_sync_queue_size(sync_config["queue_size"]),
            drop_policy=self._parse_sync_drop_policy(sync_config["drop_policy"]),
        )

    @staticmethod
    def _parse_sync_tolerance_ms(value: object) -> float:
        """Validate `sync.tolerance_ms`.

        Conflux only matches messages by time when a finite window is set:
        with an infinite window it skips the pruning step in
        `State::try_match` and pairs whatever is at the FRONT of each
        buffer -- i.e. by arrival order -- so two streams at different rates
        drift apart without bound. Measured on this repository's own
        conflux build: camera 10Hz + LiDAR 1Hz reaches a 53s gap INSIDE one
        "synchronized" group; 30Hz + 10Hz saturates at 10s; the seyond rig's
        5.4Hz + 4.4Hz passes 11s and keeps climbing. The same runs with a
        50ms window stay within 33ms.

        That failure is silent and ruinous: the solver pairs ArUco corners
        with a board pose on the assumption both saw the board at the same
        instant. Pair a camera frame with a LiDAR sweep 11s apart and the
        board has MOVED, so the solve is wrong while the reprojection error
        still looks fine. This is exactly why zero (infinite window) must be
        refused, and why the refusal has to be airtight: a bare
        `value <= 0` test does not catch `inf` (which is `> 0`) or `nan`
        (every comparison with `nan` is `False`). `float()` also turns the
        strings "inf", "Infinity" and any overflowing numeric literal such
        as "1e400" into `inf`, so the check below uses `math.isfinite`
        rather than a range comparison alone.
        """
        tolerance_ms: float | None
        try:
            tolerance_ms = None if isinstance(value, bool) else float(value)
        except (TypeError, ValueError):
            tolerance_ms = None
        if tolerance_ms is None or not math.isfinite(tolerance_ms) or tolerance_ms <= 0:
            raise ValueError(
                "sync.tolerance_ms must be a finite, strictly positive "
                f"number of milliseconds, got {value!r}"
            )
        return tolerance_ms

    @staticmethod
    def _parse_sync_queue_size(value: object) -> int:
        """Validate `sync.queue_size`.

        `bool` is a subclass of `int` in Python, so an explicit `bool` check
        is required -- otherwise `True` would silently pass as a queue size
        of 1.
        """
        if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
            raise ValueError(
                f"sync.queue_size must be a positive integer, got {value!r}"
            )
        return value

    @staticmethod
    def _parse_sync_drop_policy(value: object) -> str:
        """Validate `sync.drop_policy`."""
        if value not in VALID_SYNC_DROP_POLICIES:
            raise ValueError(
                f"sync.drop_policy must be one of {VALID_SYNC_DROP_POLICIES}, "
                f"got {value!r}"
            )
        return value

    def _run_planner(self, pipeline: PipelineConfig) -> None:
        """Run the calibration planner and attach results to pipeline."""
        pairs = [(p.device1, p.device2, p.marker) for p in self.calibration_pairs]
        assert self._reference_frame is not None  # validated in parse()
        plan = compute_plan(
            pairs=pairs,
            lidars=set(self.lidars.keys()),
            cameras=set(self.cameras.keys()),
            reference_frame=self._reference_frame,
        )

        pipeline.calibration_plan = plan
        pipeline.calibration_plan_text = format_plan(plan)

    def _device_topic(self, kind_of: str, name: str, stated: str | None) -> str:
        """Derive, or require, a device's topic according to the data source.

        What is knowable differs by source, so the rule does. Under `pcap_avi`
        LCTK drives the playback, so one source feeds both the player and the
        calibration graph and a mismatch becomes unrepresentable. Under `bag` and
        `live` -- and for a plain config with no `data:` at all -- the topic is a
        fact about the recording or the rig, so it is stated.
        """
        key = "pointcloud_topic" if kind_of == "lidar" else "image_topic"
        if self._data is not None and self._data.kind == "pcap_avi":
            derived = (
                derived_lidar_topics(name)["pointcloud"]
                if kind_of == "lidar"
                else derived_camera_topics(name)["image"]
            )
            if stated is not None:
                raise SessionError(
                    f"device '{name}' states {key}, but under data.kind 'pcap_avi' "
                    f"the topic is derived ({derived}). Stating it would "
                    "reintroduce the two-sources-of-truth mismatch the manifest "
                    "exists to remove."
                )
            return derived
        if stated is None:
            raise ValueError(f"device '{name}' requires {key}")
        return stated

    def _stated_qos(self, config: dict, where: str) -> str | None:
        """The reliability this device states, or the session's default."""
        raw = config.get("qos")
        if raw is None:
            return self._default_qos
        return parse_reliability(raw, where)

    def _resolve_transport(self) -> None:
        """Decide the reliability each sensor subscription asks for.

        Runs after the devices exist, because the answer is per topic and a
        device's topic may have been derived rather than stated. Under
        `kind: bag` the recording is the authority and a contradicting claim is
        refused here -- the alternative is M-30, where the graph launches
        cleanly and the LiDAR half never receives a message.
        """
        offered: dict[str, str] | None = None
        if self._data is not None and self._data.kind == "bag":
            assert self._data.path is not None  # parse_data guarantees it
            offered = bag_offered_reliability(self._data.path)

        for lidar in self.lidars.values():
            lidar.qos = resolve_reliability(lidar.pointcloud_topic, lidar.qos, offered)
        for camera in self.cameras.values():
            camera.qos = resolve_reliability(camera.image_topic, camera.qos, offered)

    def _verify_data_topics(self) -> None:
        """Refuse a manifest naming a topic its bag does not record.

        M-26 caught at startup rather than as a pipeline that launches cleanly
        and then sits silent forever.
        """
        if self._data is None or self._data.kind != "bag":
            return
        assert self._data.path is not None  # parse_data guarantees it for 'bag'
        wanted = [lidar.pointcloud_topic for lidar in self.lidars.values()]
        wanted += [camera.image_topic for camera in self.cameras.values()]
        produced = [target for _, target in self._data.republish]
        verify_bag_topics(self._data.path, wanted, produced)

    def _parse_devices(self, devices_config: dict) -> None:
        """Parse device definitions."""
        reject_unknown_keys("devices", devices_config, _DEVICES_KEYS)

        # Parse LiDARs
        for name, config in devices_config.get("lidars", {}).items():
            if "board_config" in config:
                raise ValueError(
                    f"LiDAR '{name}' sets retired schema key 'board_config'. "
                    "This build reads only 'detector_config' -- see "
                    "sessions/twolidar-vlp32-falcon/session.yaml, which "
                    "overrides "
                    "detector_config per lidar. The retired board-tuning "
                    "file is not automatically translatable to detector "
                    "tuning: doing so would make the device's meaning "
                    "depend on the build that opened it, the same reason a "
                    "saved detection archive is not migrated automatically "
                    "(see lidar_to_camera_solver/detection_format.py). "
                    "There is no migration tool for launch YAML; replace "
                    "'board_config' with 'detector_config' by hand."
                )
            reject_unknown_keys(f"devices.lidars.{name}", config, _LIDAR_DEVICE_KEYS)
            detector_config_override = config.get("detector_config")
            if detector_config_override:
                detector_config_override = resolve_package_path(
                    detector_config_override, self._session_dir
                )
            bbox_config_override = config.get("bbox_config")
            if bbox_config_override:
                bbox_config_override = resolve_package_path(
                    bbox_config_override, self._session_dir
                )
            self.lidars[name] = LidarDevice(
                name=name,
                pointcloud_topic=self._device_topic(
                    "lidar", name, config.get("pointcloud_topic")
                ),
                detector_config_override=detector_config_override,
                bbox_config_override=bbox_config_override,
                qos=self._stated_qos(config, f"lidar '{name}'"),
                resolution_deg=board_identity.resolution_deg(
                    config.get("profile"), config.get("angular_resolution_deg")
                ),
                accumulate_clouds=_positive_int(
                    config.get("accumulate_clouds", 1),
                    f"lidar '{name}': accumulate_clouds",
                ),
            )

        # Parse cameras
        for name, config in devices_config.get("cameras", {}).items():
            reject_unknown_keys(f"devices.cameras.{name}", config, _CAMERA_DEVICE_KEYS)
            transport = config.get("transport", "raw")
            if transport not in ("raw", "compressed"):
                raise ValueError(
                    f"camera '{name}': transport must be 'raw' or 'compressed', "
                    f"got {transport!r}"
                )
            image_topic = self._device_topic("camera", name, config.get("image_topic"))
            if transport == "compressed" and not image_topic.endswith("/compressed"):
                raise ValueError(
                    f"camera '{name}': transport 'compressed' needs the compressed topic "
                    f"itself (ending in '/compressed'), got {image_topic!r}"
                )
            max_rate_hz = config.get("max_rate_hz", 0.0)
            if (
                isinstance(max_rate_hz, bool)
                or not isinstance(max_rate_hz, (int, float))
                or not math.isfinite(max_rate_hz)
                or max_rate_hz < 0
            ):
                raise ValueError(
                    f"camera '{name}': max_rate_hz must be a finite number >= 0 "
                    f"(0 processes every frame), got {max_rate_hz!r}"
                )
            self.cameras[name] = CameraDevice(
                name=name,
                image_topic=image_topic,
                qos=self._stated_qos(config, f"camera '{name}'"),
                transport=transport,
                max_rate_hz=float(max_rate_hz),
            )

    def _parse_markers(self, markers_config: dict) -> None:
        """Parse marker definitions."""
        for name, config in markers_config.items():
            retired_keys = [
                key for key in ("type", "board_config", "aruco_config") if key in config
            ]
            if retired_keys:
                raise ValueError(
                    f"Marker '{name}' sets retired schema key(s) "
                    f"{', '.join(retired_keys)}. This build reads only "
                    "'target_config' and 'detector_config' -- see "
                    "sessions/sample3-hollow-velodyne/session.yaml for a "
                    "maintained "
                    "marker using them. The retired board/ArUco files "
                    "contain split, non-authoritative geometry, so there "
                    "is no automatic translation: doing so would make the "
                    "marker's meaning depend on the build that opened it, "
                    "the same reason a saved detection archive is not "
                    "migrated automatically (see "
                    "lidar_to_camera_solver/detection_format.py). There is "
                    "no migration tool for launch YAML; replace these keys "
                    "with 'target_config' and 'detector_config' by hand."
                )
            reject_unknown_keys(f"markers.{name}", config, _MARKER_KEYS)

            has_new_schema = "target_config" in config or "detector_config" in config
            if has_new_schema:
                self._parse_new_marker(name, config)
                continue
            raise ValueError(
                f"Marker '{name}' must provide 'target_config' and 'detector_config'."
            )

    def _parse_new_marker(self, name: str, config: dict) -> None:
        """Parse the target-definition schema without interpreting its geometry."""
        missing = [
            key for key in ("target_config", "detector_config") if not config.get(key)
        ]
        if missing:
            raise ValueError(
                f"Marker '{name}' is missing required parameter(s): "
                f"{', '.join(missing)}"
            )
        target_config = resolve_package_path(config["target_config"], self._session_dir)
        target = load_target(target_config)
        detector_config = resolve_package_path(
            config["detector_config"], self._session_dir
        )
        bbox_config = config.get("bbox_config")
        if bbox_config:
            bbox_config = resolve_package_path(bbox_config, self._session_dir)
        aruco_detector_config = config.get("aruco_detector_config")
        if aruco_detector_config:
            aruco_detector_config = resolve_package_path(
                aruco_detector_config, self._session_dir
            )

        self.markers[name] = Marker(
            name=name,
            target_config=target_config,
            target_identity=target.identity,
            detector_config=detector_config,
            bbox_config=bbox_config,
            aruco_detector_config=aruco_detector_config,
        )

    def _validate(self) -> None:
        """Validate configuration consistency."""
        all_devices = set(self.lidars.keys()) | set(self.cameras.keys())

        for pair in self.calibration_pairs:
            # Check devices exist
            if pair.device1 not in all_devices:
                raise ValueError(f"Unknown device in calibration pair: {pair.device1}")
            if pair.device2 not in all_devices:
                raise ValueError(f"Unknown device in calibration pair: {pair.device2}")

            # Check marker exists
            if pair.marker not in self.markers:
                raise ValueError(f"Unknown marker in calibration pair: {pair.marker}")

            # Check pair types are valid
            d1_is_lidar = pair.device1 in self.lidars
            d2_is_lidar = pair.device2 in self.lidars
            d1_is_camera = pair.device1 in self.cameras
            d2_is_camera = pair.device2 in self.cameras

            valid_pair = (
                (d1_is_lidar and d2_is_camera)
                or (d1_is_camera and d2_is_lidar)
                or (d1_is_lidar and d2_is_lidar)
            )

            if not valid_pair:
                raise ValueError(
                    f"Invalid device pair type: {pair.device1}, {pair.device2}. "
                    "Supported: lidar-camera, lidar-lidar"
                )

            # Several targets per sensor are allowed: a LiDAR runs one detector per
            # marker and a camera one ArUco locator per target (see
            # _derive_pipeline); LiDAR identity between them is board_identity.py's.

    def _get_device_type(self, device_name: str) -> DeviceType:
        """Get the type of a device by name."""
        if device_name in self.lidars:
            return DeviceType.LIDAR
        elif device_name in self.cameras:
            return DeviceType.CAMERA
        else:
            raise ValueError(f"Unknown device: {device_name}")

    def _derive_pipeline(self) -> PipelineConfig:
        """Derive the complete pipeline configuration from parsed config."""
        assert self._sync is not None  # _parse_sync always sets it or raises
        config = PipelineConfig(
            lidars=dict(self.lidars),
            cameras=dict(self.cameras),
            sync=self._sync,
            assisted=self._assisted,
            constellation=self._constellation,
            target_pairs=self.target_pairs,
            data=self._data,
            manifest_path=str(self.config_path.resolve()),
            solver_mode=self._solver_mode,
        )

        # Collect unique (lidar, marker) pairs for board detectors
        lidar_marker_pairs: set[tuple[str, str]] = set()
        for pair in self.calibration_pairs:
            if pair.device1 in self.lidars:
                lidar_marker_pairs.add((pair.device1, pair.marker))
            if pair.device2 in self.lidars:
                lidar_marker_pairs.add((pair.device2, pair.marker))

        # Create lidar_board_detector nodes
        for lidar_name, marker_name in sorted(lidar_marker_pairs):
            lidar = self.lidars[lidar_name]
            marker = self.markers[marker_name]

            # bbox_config is NOT unconditionally required here: it is read
            # only when the detector tuning file selects detection_mode=bbox,
            # and that file is an opaque path to this parser. Both cases are
            # live -- sample_data.yaml's detector tuning is now
            # config/board/hollow_1000/velodyne_bbox.json5, which is bbox
            # mode and genuinely needs its crop box, and it is the only
            # maintained example that does. Only the node parses detector
            # tuning, so only the node can tell the two apart; it owns the
            # rule and reports it as "bbox_file is required when
            # detector_config selects detection_mode=bbox"
            # (ros/lidar_board_detector/src/main.rs). Enforcement therefore
            # moved from launch parse to node startup.

            node_name = f"board_detector_{lidar_name}_{marker_name}"
            namespace = f"calibration/{lidar_name}_{marker_name}"
            output_topic = f"/{namespace}/calibration_board_detections"

            # Per-lidar overrides take precedence over marker-level configs
            detector_config = lidar.detector_config_override or marker.detector_config
            bbox_config = lidar.bbox_config_override or marker.bbox_config

            config.lidar_board_detectors.append(
                LidarBoardDetectorNode(
                    node_name=node_name,
                    namespace=namespace,
                    lidar_name=lidar_name,
                    marker_name=marker_name,
                    pointcloud_topic=lidar.pointcloud_topic,
                    target_config=marker.target_config,
                    target_identity=marker.target_identity,
                    detector_config=detector_config,
                    bbox_config=bbox_config,
                    output_topic=output_topic,
                    use_best_effort_qos=lidar.qos == BEST_EFFORT,
                    accumulate_clouds=lidar.accumulate_clouds,
                )
            )

        # Collect unique cameras for aruco locators
        cameras_needed: set[str] = set()
        for pair in self.calibration_pairs:
            if pair.device1 in self.cameras:
                cameras_needed.add(pair.device1)
            if pair.device2 in self.cameras:
                cameras_needed.add(pair.device2)

        # Create aruco_locator_node nodes
        self._aruco_topics: dict[tuple[str, str], str] = {}
        for camera_name in sorted(cameras_needed):
            camera = self.cameras[camera_name]

            # M-10 / Constellation phase 5: one aruco_locator per (camera, Target
            # Identity). A locator reads one target's ids, so a camera that sees two
            # boards runs two, each in its own namespace; the solver for a pair takes
            # the locator for its marker's target. With one target the namespace is
            # the camera's alone, exactly as before.
            markers_by_identity: dict = {}
            for pair in self.calibration_pairs:
                if camera_name in (pair.device1, pair.device2):
                    marker = self.markers[pair.marker]
                    markers_by_identity.setdefault(marker.target_identity, []).append(
                        pair.marker
                    )

            # The detector tuning is per camera: one image stream, one way to find
            # markers in it (H-08). Markers that omit the key use the shipped default.
            aruco_detector_configs = set()
            for pair in self.calibration_pairs:
                if camera_name in (pair.device1, pair.device2):
                    marker = self.markers[pair.marker]
                    aruco_detector_configs.add(
                        marker.aruco_detector_config
                        or resolve_package_path(
                            DEFAULT_ARUCO_DETECTOR_CONFIG, self._session_dir
                        )
                    )

            if len(aruco_detector_configs) > 1:
                raise ValueError(
                    f"Camera {camera_name} observes markers with different ArUco detector "
                    f"configs {sorted(aruco_detector_configs)}; one camera uses one. Use "
                    "the same aruco_detector_config for all boards this camera observes."
                )
            aruco_detector_config = next(iter(aruco_detector_configs))

            several = len(markers_by_identity) > 1
            for identity, marker_names in markers_by_identity.items():
                first = min(marker_names)
                suffix = f"_{first}" if several else ""
                node_name = f"aruco_locator_{camera_name}{suffix}"
                namespace = f"calibration/{camera_name}{suffix}"
                output_topic = f"/{namespace}/aruco_detections"
                for name in marker_names:
                    self._aruco_topics[(camera_name, name)] = output_topic

                config.aruco_locators.append(
                    ArucoLocatorNode(
                        node_name=node_name,
                        namespace=namespace,
                        camera_name=camera_name,
                        image_topic=camera.image_topic,
                        target_config=self.markers[first].target_config,
                        target_identity=identity,
                        aruco_detector_config=aruco_detector_config,
                        output_topic=output_topic,
                        use_best_effort_qos=camera.qos == BEST_EFFORT,
                        transport=camera.transport,
                        max_rate_hz=camera.max_rate_hz,
                    )
                )

        # Create solver nodes for each calibration pair
        for pair in self.calibration_pairs:
            d1_type = self._get_device_type(pair.device1)
            d2_type = self._get_device_type(pair.device2)

            if d1_type == DeviceType.LIDAR and d2_type == DeviceType.CAMERA:
                self._add_lidar_camera_solver(
                    config, pair.device1, pair.device2, pair.marker
                )
            elif d1_type == DeviceType.CAMERA and d2_type == DeviceType.LIDAR:
                self._add_lidar_camera_solver(
                    config, pair.device2, pair.device1, pair.marker
                )
            elif d1_type == DeviceType.LIDAR and d2_type == DeviceType.LIDAR:
                self._add_lidar_lidar_solver(
                    config, pair.device1, pair.device2, pair.marker
                )

        return config

    def _add_lidar_camera_solver(
        self,
        config: PipelineConfig,
        lidar_name: str,
        camera_name: str,
        marker_name: str,
    ) -> None:
        """Add a lidar-camera solver node to the config."""
        camera = self.cameras[camera_name]
        marker = self.markers[marker_name]

        node_name = f"solver_{lidar_name}_{camera_name}"
        namespace = f"calibration/{lidar_name}_{camera_name}"

        # Find the board detector output topic (matches lidar_board_detector's publisher)
        board_topic = (
            f"/calibration/{lidar_name}_{marker_name}/calibration_board_detections"
        )
        aruco_topic = self._aruco_topics[(camera_name, marker_name)]
        output_topic = f"/{namespace}/extrinsic_transform"

        config.lidar_camera_solvers.append(
            LidarCameraSolverNode(
                node_name=node_name,
                namespace=namespace,
                lidar_name=lidar_name,
                camera_name=camera_name,
                marker_name=marker_name,
                board_detections_topic=board_topic,
                aruco_detections_topic=aruco_topic,
                # The solver derives camera_info from this and subscribes a raw
                # preview on it, so it gets the base topic, not `<base>/compressed`.
                camera_topic=base_image_topic(camera.image_topic),
                target_config=marker.target_config,
                target_identity=marker.target_identity,
                output_topic=output_topic,
                use_best_effort_qos=camera.qos == BEST_EFFORT,
            )
        )

    def _add_lidar_lidar_solver(
        self,
        config: PipelineConfig,
        lidar1_name: str,
        lidar2_name: str,
        marker_name: str,
    ) -> None:
        """Add a lidar-lidar solver node to the config."""
        node_name = f"solver_{lidar1_name}_{lidar2_name}"
        namespace = f"calibration/{lidar1_name}_{lidar2_name}"

        # Find the board detector output topics (matches lidar_board_detector's publisher)
        lidar1_topic = (
            f"/calibration/{lidar1_name}_{marker_name}/calibration_board_detections"
        )
        lidar2_topic = (
            f"/calibration/{lidar2_name}_{marker_name}/calibration_board_detections"
        )
        output_topic = f"/{namespace}/lidar_to_lidar_transform"

        config.lidar_lidar_solvers.append(
            LidarLidarSolverNode(
                node_name=node_name,
                namespace=namespace,
                lidar1_name=lidar1_name,
                lidar2_name=lidar2_name,
                marker_name=marker_name,
                lidar1_detections_topic=lidar1_topic,
                lidar2_detections_topic=lidar2_topic,
                output_topic=output_topic,
            )
        )


def parse_config(config_path: str) -> PipelineConfig:
    """Convenience function to parse a configuration file."""
    parser = CalibrationConfigParser(config_path)
    return parser.parse()
