use anyhow::{anyhow, bail, Result};
use arc_swap::ArcSwap;
use aruco_config::ArucoDetectorParams;
use aruco_detector::multi_aruco::ImageMarker;
use aruco_locator::{ArucoDetector, ArucoDetectorConfig};
use calibration_target::{TargetIdentity, ValidatedTarget};
use geometry_msgs::msg::{Point, Pose, PoseWithCovariance, Quaternion};
use lctk_interfaces::msg::CalibrationTargetIdentity;
use opencv::{
    core::{Mat, Scalar, CV_8UC1, CV_8UC3, CV_8UC4},
    imgproc::{self, FONT_HERSHEY_SIMPLEX, LINE_8},
    prelude::*,
};
use rclrs::{PublisherOptions, SubscriptionOptions, *};
use sensor_msgs::msg::{CameraInfo, CompressedImage, Image as ImageMsg};
use std::{
    sync::{
        atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering},
        Arc,
    },
    time::Duration,
};
use std_msgs::msg::Header;
use vision_msgs::msg::{
    BoundingBox2D, Detection2D, Detection2DArray, ObjectHypothesis, ObjectHypothesisWithPose,
    Point2D, Pose2D,
};

// Binary name for logging
const LOGGER_NAME: &str = env!("CARGO_BIN_NAME");

/// The identity topic is deliberately relative: launch namespaces one locator per camera.
const TARGET_IDENTITY_TOPIC: &str = "target_identity";

/// Build the latched identity publisher options in one testable place.
fn target_identity_publisher_options() -> PublisherOptions<'static> {
    let mut options = PublisherOptions::new(TARGET_IDENTITY_TOPIC);
    options.qos = QoSProfile {
        history: QoSHistoryPolicy::KeepLast { depth: 1 },
        ..QoSProfile::default().reliable().transient_local()
    };
    options
}

/// Convert aruco_locator::DetectionResult to Detection2DArray message
fn convert_detection_result(
    result: &aruco_locator::DetectionResult,
    header: Header,
) -> Detection2DArray {
    let mut detections = Vec::new();

    // Convert each detected marker
    if result.markers_found {
        for (i, &marker_id) in result.marker_ids.iter().enumerate() {
            if let Some(marker) = result.markers.get(i) {
                match convert_marker_to_detection2d(marker_id, marker, &header) {
                    Ok(detection) => detections.push(detection),
                    Err(e) => {
                        log_warn!(LOGGER_NAME, "Failed to convert marker {marker_id}: {e}");
                        continue;
                    }
                }
            }
        }
    }

    Detection2DArray { header, detections }
}

/// Convert a single marker to Detection2D message
fn convert_marker_to_detection2d(
    marker_id: i32,
    marker: &ImageMarker,
    header: &Header,
) -> Result<Detection2D> {
    // Convert corners from nalgebra Point2 to vision_msgs Point2D
    let corners: Vec<Point2D> = marker
        .corners
        .iter()
        .map(|corner| Point2D {
            x: corner.x as f64,
            y: corner.y as f64,
        })
        .collect();

    // Calculate bounding box from corners (kept for generic viewers)
    let bbox = calculate_bounding_box(&corners);

    // C-01: carry the REAL detected marker corners through the message.
    //
    // The axis-aligned `bbox` loses all rotation and perspective information, so
    // reconstructing corners from `center +/- size/2` downstream yields biased
    // PnP correspondences for any non-fronto-parallel view. Instead we publish
    // one `ObjectHypothesisWithPose` per corner (in the detector's order:
    // top-left, top-right, bottom-right, bottom-left), storing the pixel corner
    // in `pose.position.{x,y}`. The extrinsic solvers read these back directly.
    let results: Vec<ObjectHypothesisWithPose> = corners
        .iter()
        .map(|corner| ObjectHypothesisWithPose {
            hypothesis: ObjectHypothesis {
                class_id: marker_id.to_string(),
                score: 1.0, // ArUco detections are binary (detected or not)
            },
            pose: PoseWithCovariance {
                pose: Pose {
                    position: Point {
                        x: corner.x,
                        y: corner.y,
                        z: 0.0,
                    },
                    orientation: Quaternion {
                        x: 0.0,
                        y: 0.0,
                        z: 0.0,
                        w: 1.0,
                    },
                },
                covariance: [0.0; 36], // 6x6 covariance matrix
            },
        })
        .collect();

    Ok(Detection2D {
        header: header.clone(),
        results,
        bbox,
        id: format!("aruco_{marker_id}"),
    })
}

/// Calculate bounding box from corner points
fn calculate_bounding_box(corners: &[Point2D]) -> BoundingBox2D {
    if corners.is_empty() {
        return BoundingBox2D {
            center: Pose2D {
                position: Point2D { x: 0.0, y: 0.0 },
                theta: 0.0,
            },
            size_x: 0.0,
            size_y: 0.0,
        };
    }

    // Find min/max x and y coordinates
    let min_x = corners.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
    let max_x = corners
        .iter()
        .map(|p| p.x)
        .fold(f64::NEG_INFINITY, f64::max);
    let min_y = corners.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
    let max_y = corners
        .iter()
        .map(|p| p.y)
        .fold(f64::NEG_INFINITY, f64::max);

    // Calculate center and size
    let center_x = (min_x + max_x) / 2.0;
    let center_y = (min_y + max_y) / 2.0;
    let size_x = max_x - min_x;
    let size_y = max_y - min_y;

    BoundingBox2D {
        center: Pose2D {
            position: Point2D {
                x: center_x,
                y: center_y,
            },
            theta: 0.0, // TODO: Calculate actual rotation if needed
        },
        size_x,
        size_y,
    }
}

/// ArUco detection ROS 2 node
#[allow(dead_code)]

/// The image subscription, whichever transport the session chose.
enum ImageSubscription {
    Raw(Subscription<ImageMsg>),
    Compressed(Subscription<CompressedImage>),
}

/// Admits at most `rate_hz` frames per second of *header* time, so a bag replayed
/// at any speed drops the same frames. A stamp that goes backwards (a replay
/// restarting) is admitted and restarts the count.
struct FrameThrottle {
    min_interval_s: f64,
    last_s: std::sync::Mutex<Option<f64>>,
}

impl FrameThrottle {
    fn new(rate_hz: f64) -> Self {
        let min_interval_s = if rate_hz > 0.0 { 1.0 / rate_hz } else { 0.0 };
        Self {
            min_interval_s,
            last_s: std::sync::Mutex::new(None),
        }
    }

    fn admit(&self, header: &Header) -> bool {
        if self.min_interval_s == 0.0 {
            return true;
        }
        let t = header.stamp.sec as f64 + header.stamp.nanosec as f64 * 1e-9;
        let mut last = self.last_s.lock().unwrap_or_else(|e| e.into_inner());
        // A 1% tolerance keeps a 10 Hz throttle on a 30 Hz camera at every third frame
        // instead of every fourth, despite stamp jitter.
        let admit = match *last {
            None => true,
            Some(previous) => t < previous || t - previous >= 0.99 * self.min_interval_s,
        };
        if admit {
            *last = Some(t);
        }
        admit
    }
}

pub struct ArucoLocatorNode {
    _camera_info_subscription: Subscription<CameraInfo>,
    _image_subscription: ImageSubscription,
    detection_publisher: Publisher<Detection2DArray>,
    overlay_publisher: Option<Publisher<ImageMsg>>,
    // Latched identity of the Target Definition used to construct this detector.
    // Keeping the publisher alive retains its sample for solvers that subscribe later.
    _target_identity_publisher: Publisher<CalibrationTargetIdentity>,
    detector_state: Arc<ArcSwap<Option<Arc<ArucoDetector>>>>,
    aruco_pattern: Arc<aruco_config::MultiArucoPattern>,
    debug_overlay_enabled: bool,
}

impl ArucoLocatorNode {
    /// Create a new ArUco locator node
    pub fn new(node: &Node) -> Result<Self> {
        // Create the detector state using ArcSwap for lock-free access.
        // The detector owns the intrinsics (it needs them to rectify), so there is deliberately
        // no second copy of the camera matrix / distortion coefficients in this node — that
        // duplication is what allowed the image to be rectified twice (C-03).
        let detector_state = Arc::new(ArcSwap::from_pointee(None));

        // Target Definition owns physical marker layout, IDs, paper placement and
        // dictionary. Detector tuning remains a separate parameter below.
        let target_config_file = node
            .declare_parameter::<Arc<str>>("target_config")
            .optional()?
            .get()
            .filter(|value| !value.is_empty())
            .ok_or_else(|| anyhow!("target_config is required"))?;

        log_info!(LOGGER_NAME, "Using Target Definition: {target_config_file}");
        let target = Arc::new(Self::load_target(&target_config_file)?);
        // The low-level detector and debug overlay still consume this legacy shape,
        // but it is derived exclusively from the immutable Target Definition.
        let aruco_pattern = Arc::new(aruco_config::MultiArucoPattern::from_target(&target)?);

        // Detector tuning (H-08: sub-pixel corner refinement). Kept in a file separate from the
        // pattern, because the pattern describes the printed board and is also read by
        // aruco_generator_node to produce it.
        let aruco_detector_config_file = node
            .declare_parameter::<Arc<str>>("aruco_detector_config_file")
            .mandatory()?
            .get()
            .to_string();

        log_info!(
            LOGGER_NAME,
            "Using ArUco detector config file: {aruco_detector_config_file}"
        );

        let detector_params = Self::load_detector_params(&aruco_detector_config_file)?;
        log_info!(
            LOGGER_NAME,
            "Corner refinement: {:?} (win_size={}, max_iterations={}, min_accuracy={})",
            detector_params.corner_refinement.method,
            detector_params.corner_refinement.win_size,
            detector_params.corner_refinement.max_iterations,
            detector_params.corner_refinement.min_accuracy
        );

        // Get debug overlay parameter (default: false)
        let debug_overlay_enabled = node
            .declare_parameter("debug_overlay_enabled")
            .default(false)
            .mandatory()?
            .get();

        log_info!(
            LOGGER_NAME,
            "Debug overlay enabled: {debug_overlay_enabled}"
        );

        // Get QoS parameter for sensor input topics
        let use_best_effort_qos = node
            .declare_parameter("use_best_effort_qos")
            .default(true)
            .mandatory()?
            .get();

        log_info!(
            LOGGER_NAME,
            "Using {} QoS for sensor input topics",
            if use_best_effort_qos {
                "best effort"
            } else {
                "reliable"
            }
        );

        // Constellation (#4): "compressed" subscribes to sensor_msgs/CompressedImage,
        // for cameras streamed from another host; "raw" keeps sensor_msgs/Image.
        let image_transport: String = node
            .declare_parameter::<Arc<str>>("image_transport")
            .default("raw".into())
            .mandatory()?
            .get()
            .to_string();
        if image_transport != "raw" && image_transport != "compressed" {
            bail!("image_transport must be 'raw' or 'compressed', got '{image_transport}'");
        }
        // Frames closer than 1/max_rate_hz (by header stamp, so a replay at any speed
        // drops the same frames) are skipped. 0 processes every frame.
        let max_rate_hz: f64 = node
            .declare_parameter("max_rate_hz")
            .default(0.0)
            .mandatory()?
            .get();
        if !(max_rate_hz >= 0.0 && max_rate_hz.is_finite()) {
            bail!("max_rate_hz must be finite and >= 0, got {max_rate_hz}");
        }
        log_info!(
            LOGGER_NAME,
            "Image transport: {image_transport}; max rate: {}",
            if max_rate_hz > 0.0 {
                format!("{max_rate_hz} Hz")
            } else {
                "every frame".to_string()
            }
        );

        // ROS 2 Best Practice: Subscribe to base topics and let launch files handle remapping
        // The node subscribes to generic "image" topic (remapped by launch file)
        // and derives the camera_info topic from the image topic namespace
        let image_topic = "image";

        // Reliability for this camera's image and camera_info, resolved per
        // device by the session (see lctk_launch/transport.py). Asking for
        // RELIABLE against a BEST_EFFORT publisher receives nothing at all.
        //
        // Depth stays 10 in both cases; it used to fall to 1 alongside
        // BEST_EFFORT, which cost frames during a burst without preventing any
        // staleness the node does not already handle.
        let qos_profile = if use_best_effort_qos {
            QoSProfile {
                history: rclrs::QoSHistoryPolicy::KeepLast { depth: 10 },
                ..QoSProfile::sensor_data_default() // BEST_EFFORT
            }
        } else {
            QoSProfile::default() // RELIABLE, depth 10
        };

        // First create image subscription to get the resolved topic name
        let mut image_options = SubscriptionOptions::new(image_topic);
        image_options.qos = qos_profile;

        // Create a temporary subscription to get resolved topic name. It must have the
        // transport's own type: rclrs releases it lazily, and one participant cannot
        // hold two subscriptions of different types on one topic.
        let temp_image_subscription = if image_transport == "compressed" {
            ImageSubscription::Compressed(
                node.create_subscription(image_options, |_: CompressedImage| {})?,
            )
        } else {
            ImageSubscription::Raw(node.create_subscription(image_options, |_: ImageMsg| {})?)
        };
        let resolved_image_topic = match &temp_image_subscription {
            ImageSubscription::Raw(sub) => sub.topic_name().clone(),
            ImageSubscription::Compressed(sub) => sub.topic_name().clone(),
        };
        // image_transport convention: `<base>/compressed` carries `<base>`, whose
        // camera_info is the sibling of `<base>`.
        let base_image_topic = if image_transport == "compressed" {
            resolved_image_topic
                .strip_suffix("/compressed")
                .unwrap_or(&resolved_image_topic)
                .to_string()
        } else {
            resolved_image_topic.clone()
        };
        let resolved_image_topic = base_image_topic;

        // Derive camera_info topic from resolved image topic
        let camera_info_topic = if let Some(last_slash) = resolved_image_topic.rfind('/') {
            let base_path = &resolved_image_topic[..last_slash];
            format!("{}/camera_info", base_path)
        } else {
            "camera_info".to_string()
        };

        log_info!(
            LOGGER_NAME,
            "Resolved image topic: {}",
            resolved_image_topic
        );
        log_info!(
            LOGGER_NAME,
            "Derived camera_info topic: {}",
            camera_info_topic
        );

        // Detections are LCTK's own topic -- published here, subscribed only by
        // LCTK's solvers -- so there is nothing for a session to decide and it
        // is pinned RELIABLE. The sensor answer above governs only what this
        // node receives.
        let mut detection_pub_opts = PublisherOptions::new("aruco_detections");
        detection_pub_opts.qos = QoSProfile {
            history: QoSHistoryPolicy::KeepLast { depth: 10 },
            ..QoSProfile::default() // RELIABLE
        };
        let detection_publisher = node.create_publisher(detection_pub_opts)?;

        // Calibration identity is state, not a stream: a solver that starts after
        // this observer must receive the same sample immediately. Keep this topic
        // relative so each generated observer namespace has its own identity.
        let target_identity_publisher =
            node.create_publisher(target_identity_publisher_options())?;
        target_identity_publisher.publish(Self::identity_message(target.identity()))?;
        log_info!(
            LOGGER_NAME,
            "Publishing target identity {}@{} (latched on {TARGET_IDENTITY_TOPIC})",
            target.identity().target_id,
            target.identity().revision
        );

        // Create overlay publisher if debug is enabled (BEST_EFFORT QoS for image streaming)
        let overlay_publisher = if debug_overlay_enabled {
            let mut overlay_pub_opts = PublisherOptions::new("image_with_detections");
            overlay_pub_opts.qos = QoSProfile {
                history: QoSHistoryPolicy::KeepLast { depth: 1 },
                ..QoSProfile::sensor_data_default() // BEST_EFFORT
            };
            Some(node.create_publisher(overlay_pub_opts)?)
        } else {
            None
        };

        // Subscribe to camera_info using derived topic name
        let detector_state_camera_info = Arc::clone(&detector_state);
        let target_for_callback = Arc::clone(&target);
        let mut camera_info_options = SubscriptionOptions::new(&camera_info_topic);
        camera_info_options.qos = qos_profile;
        let camera_info_subscription =
            node.create_subscription(camera_info_options, move |msg: CameraInfo| {
                Self::camera_info_callback(
                    msg,
                    Arc::clone(&detector_state_camera_info),
                    Arc::clone(&target_for_callback),
                    detector_params,
                );
            })?;
        // Replace temporary subscription with actual image subscription
        std::mem::drop(temp_image_subscription); // Drop the temporary subscription

        let detector_state_image = Arc::clone(&detector_state);
        let detection_publisher_image = detection_publisher.clone();
        let overlay_publisher_image = overlay_publisher.clone();
        let aruco_pattern_image = Arc::clone(&aruco_pattern);

        let mut image_options = SubscriptionOptions::new(image_topic);
        image_options.qos = qos_profile;
        let throttle = Arc::new(FrameThrottle::new(max_rate_hz));
        let image_subscription = if image_transport == "compressed" {
            ImageSubscription::Compressed(node.create_subscription(
                image_options,
                move |msg: CompressedImage| {
                    if !throttle.admit(&msg.header) {
                        return;
                    }
                    let image = match Self::decode_compressed(&msg) {
                        Ok(image) => image,
                        Err(e) => {
                            log_warn!(LOGGER_NAME, "Failed to decode compressed image: {e}");
                            return;
                        }
                    };
                    Self::image_callback(
                        image,
                        Arc::clone(&detector_state_image),
                        &detection_publisher_image,
                        &overlay_publisher_image,
                        Arc::clone(&aruco_pattern_image),
                        debug_overlay_enabled,
                    );
                },
            )?)
        } else {
            ImageSubscription::Raw(node.create_subscription(
                image_options,
                move |msg: ImageMsg| {
                    if !throttle.admit(&msg.header) {
                        return;
                    }
                    Self::image_callback(
                        msg,
                        Arc::clone(&detector_state_image),
                        &detection_publisher_image,
                        &overlay_publisher_image,
                        Arc::clone(&aruco_pattern_image),
                        debug_overlay_enabled,
                    );
                },
            )?)
        };

        log_info!(
            LOGGER_NAME,
            "Successfully subscribed to image and camera_info topics"
        );
        log_info!(
            LOGGER_NAME,
            "Will publish ArUco detections to /aruco_detections"
        );

        // Create the simplified node instance
        let node_instance = Self {
            _camera_info_subscription: camera_info_subscription,
            _image_subscription: image_subscription,
            detection_publisher,
            overlay_publisher,
            _target_identity_publisher: target_identity_publisher,
            detector_state,
            aruco_pattern,
            debug_overlay_enabled,
        };

        Ok(node_instance)
    }

    /// Handle camera info updates
    fn camera_info_callback(
        camera_info: CameraInfo,
        detector_state: Arc<ArcSwap<Option<Arc<ArucoDetector>>>>,
        target: Arc<ValidatedTarget>,
        detector_params: ArucoDetectorParams,
    ) {
        // Check if detector is already initialized (lock-free read)
        let already_initialized = detector_state.load().is_some();

        // Debug: Log when camera_info is received (only log first time for clarity)
        if !already_initialized {
            log_info!(
                LOGGER_NAME,
                "Received camera_info: {}x{}, frame_id={}",
                camera_info.width,
                camera_info.height,
                camera_info.header.frame_id
            );
        }

        let config = match ArucoDetectorConfig::from_target(camera_info, &target, detector_params) {
            Ok(config) => config,
            Err(e) => {
                log_error!(
                    LOGGER_NAME,
                    "Failed to derive ArUco detector from target: {e}"
                );
                return;
            }
        };

        let detector = match ArucoDetector::new(config) {
            Ok(detector) => detector,
            Err(e) => {
                log_error!(LOGGER_NAME, "Failed to create ArUco detector: {e}");
                return;
            }
        };

        // Store detector using ArcSwap
        detector_state.store(Arc::new(Some(Arc::new(detector))));

        // Only log initialization message once
        if !already_initialized {
            log_info!(LOGGER_NAME, "ArUco detector initialized");
        }
    }

    /// Load detector tuning (corner refinement, adaptive threshold) from its config file.
    fn load_detector_params(config_file: &str) -> Result<ArucoDetectorParams> {
        let json5_text = std::fs::read_to_string(config_file)?;
        let params: ArucoDetectorParams = json5::from_str(&json5_text)?;
        Ok(params)
    }

    fn load_target(config_file: &str) -> Result<ValidatedTarget> {
        let bytes = std::fs::read(config_file)?;
        ValidatedTarget::parse_json5(&bytes)
    }

    fn identity_message(identity: &TargetIdentity) -> CalibrationTargetIdentity {
        CalibrationTargetIdentity {
            schema_version: identity.schema_version,
            target_id: identity.target_id.clone(),
            revision: identity.revision,
            semantic_sha256: identity.semantic_sha256.clone(),
            board_frame_convention: identity.board_frame_convention.clone(),
        }
    }

    /// Detect markers in the incoming image.
    ///
    /// H-08: detection runs on the RAW frame. Sub-pixel corner refinement reads image gradients,
    /// and `undistort` resamples the image bilinearly, which blunts exactly those gradients. The
    /// detector refines on the raw pixels and then maps the corners into the rectified frame with
    /// `undistortPoints`, so the published corners still pair with `K` and zero distortion.
    ///
    /// The full-frame rectification survives only to draw the debug overlay in the same frame the
    /// corners are reported in — so it is skipped entirely when the overlay is off, which saves a
    /// full-image warp per frame.
    fn process_image(
        msg: &ImageMsg,
        detector: &ArucoDetector,
        want_overlay: bool,
    ) -> Result<(aruco_locator::DetectionResult, Option<Mat>)> {
        // Validate image encoding and convert to OpenCV Mat
        let mat = Self::ros_image_to_opencv_mat(msg)?;

        let detection_result = detector.detect_markers(&mat)?;

        let overlay_base = want_overlay.then(|| detector.rectify(&mat)).transpose()?;

        Ok((detection_result, overlay_base))
    }

    /// Convert ROS Image message to OpenCV Mat with proper encoding handling
    fn ros_image_to_opencv_mat(msg: &ImageMsg) -> Result<Mat> {
        // Validate data size
        let expected_size = (msg.step * msg.height) as usize;
        if msg.data.len() < expected_size {
            bail!(
                "Image data size ({}) is smaller than expected ({})",
                msg.data.len(),
                expected_size
            );
        }

        // Determine OpenCV type based on encoding
        let cv_type = match msg.encoding.as_str() {
            "mono8" => CV_8UC1,
            "bgr8" | "rgb8" => CV_8UC3,
            "bgra8" | "rgba8" => CV_8UC4,
            // Add more encodings as needed
            _ => bail!("Unsupported image encoding: {}", msg.encoding),
        };

        // Create OpenCV Mat with proper validation
        let mat = unsafe {
            Mat::new_rows_cols_with_data(
                msg.height as i32,
                msg.width as i32,
                cv_type,
                msg.data.as_ptr() as *mut std::ffi::c_void,
                msg.step as usize, // Use actual step from message
            )?
        };

        // Convert all formats to BGR for ArUco detection compatibility
        // ArUco detector expects CV_8UC1 or CV_8UC3 (grayscale or BGR)
        let processed_mat = match msg.encoding.as_str() {
            "bgr8" => mat, // Already in correct format
            "rgb8" => {
                let mut bgr_mat = Mat::default();
                imgproc::cvt_color(&mat, &mut bgr_mat, imgproc::COLOR_RGB2BGR, 0)?;
                bgr_mat
            }
            "bgra8" => {
                let mut bgr_mat = Mat::default();
                imgproc::cvt_color(&mat, &mut bgr_mat, imgproc::COLOR_BGRA2BGR, 0)?;
                bgr_mat
            }
            "rgba8" => {
                let mut bgr_mat = Mat::default();
                imgproc::cvt_color(&mat, &mut bgr_mat, imgproc::COLOR_RGBA2BGR, 0)?;
                bgr_mat
            }
            "mono8" => mat, // Grayscale is already compatible with ArUco detector
            _ => mat,       // Should not reach here due to earlier validation
        };

        Ok(processed_mat)
    }

    /// Process incoming image messages and publish detection results
    fn image_callback(
        msg: ImageMsg,
        detector_state: Arc<ArcSwap<Option<Arc<ArucoDetector>>>>,
        detection_publisher: &Publisher<Detection2DArray>,
        overlay_publisher: &Option<Publisher<ImageMsg>>,
        aruco_pattern: Arc<aruco_config::MultiArucoPattern>,
        debug_overlay_enabled: bool,
    ) {
        // Get detector (lock-free read with ArcSwap). The detector is created only once
        // camera_info has arrived, so its presence is also the camera_info readiness check.
        let detector = {
            let state = detector_state.load();
            match state.as_ref() {
                Some(detector) => Arc::clone(detector),
                None => {
                    // Detector not initialized yet, skip this frame
                    // Log periodically to indicate waiting for camera_info.
                    // L-05: atomic counter (no `static mut`, which is a data race
                    // under a multithreaded executor and a hard error in edition 2024).
                    static NO_DETECTOR_COUNT: AtomicU32 = AtomicU32::new(0);
                    if NO_DETECTOR_COUNT
                        .fetch_add(1, Ordering::Relaxed)
                        .is_multiple_of(60)
                    {
                        log_warn!(
                            LOGGER_NAME,
                            "Received image but detector not initialized yet - waiting for camera_info"
                        );
                    }
                    return;
                }
            }
        };

        match Self::process_image(&msg, &detector, debug_overlay_enabled) {
            Ok((detection_result, overlay_base)) => {
                // Create message header
                let header = Header {
                    stamp: msg.header.stamp.clone(),
                    frame_id: msg.header.frame_id.clone(),
                };

                // Convert detection result to vision_msgs Detection2DArray
                let detection_msg = convert_detection_result(&detection_result, header);

                // Marker count at the previous frame, so both branches below can see
                // it. (L-05: atomic, not `static mut`.)
                static LAST_DETECTION_COUNT: AtomicUsize = AtomicUsize::new(0);

                // Only log summary info, not details
                if detection_msg.detections.is_empty() {
                    // Reset the "last count" so that RECOVERING from zero logs again.
                    // Without this, LAST_DETECTION_COUNT stayed at its pre-blackout
                    // value, markers coming back was silent, and a log could not say
                    // whether the camera side ever recovered -- which is exactly the
                    // question when the solver reports no usable detection pair.
                    LAST_DETECTION_COUNT.store(0, Ordering::Relaxed);
                    // Only log occasionally for no detections to avoid spam
                    // (L-05: atomic, not `static mut`)
                    static NO_DETECTION_COUNT: AtomicU32 = AtomicU32::new(0);
                    if NO_DETECTION_COUNT
                        .fetch_add(1, Ordering::Relaxed)
                        .is_multiple_of(30)
                    {
                        // Log every 30th frame (approximately once per second at 30fps)
                        log_warn!(
                            LOGGER_NAME,
                            "No ArUco markers detected (suppressing repeated messages)"
                        );
                    }
                } else {
                    // Log only a brief summary when markers are detected
                    let current_count = detection_msg.detections.len();
                    if LAST_DETECTION_COUNT.swap(current_count, Ordering::Relaxed) != current_count
                    {
                        // Only log when the number of detected markers changes
                        log_info!(
                            LOGGER_NAME,
                            "Detected {} ArUco markers: {:?}",
                            current_count,
                            detection_result.marker_ids
                        );
                    }
                }

                // Publish the detection result
                if let Err(e) = detection_publisher.publish(&detection_msg) {
                    log_error!(LOGGER_NAME, "Failed to publish detection result: {e}");
                }

                // Create and publish overlay image if debug is enabled. `overlay_base` is the
                // rectified frame, which is the frame the corners are reported in.
                if let Some(overlay_base) = &overlay_base {
                    Self::publish_debug_overlay(
                        &msg,
                        overlay_base,
                        &detection_result,
                        overlay_publisher,
                        &aruco_pattern,
                    );
                }
            }
            Err(e) => {
                log_error!(LOGGER_NAME, "ArUco detection failed: {e}");
            }
        }
    }

    /// Publish debug overlay image with ArUco detection visualizations
    fn publish_debug_overlay(
        original_image: &ImageMsg,
        processed_image: &Mat,
        detection_result: &aruco_locator::DetectionResult,
        overlay_publisher: &Option<Publisher<ImageMsg>>,
        aruco_pattern: &aruco_config::MultiArucoPattern,
    ) {
        if let Some(overlay_pub) = overlay_publisher {
            match Self::create_overlay_image(
                original_image,
                processed_image,
                detection_result,
                aruco_pattern,
            ) {
                Ok(overlay_image) => {
                    if let Err(e) = overlay_pub.publish(&overlay_image) {
                        log_error!(LOGGER_NAME, "Failed to publish overlay image: {e}");
                    }
                }
                Err(e) => {
                    log_error!(LOGGER_NAME, "Failed to create overlay image: {e}");
                }
            }
        }
    }

    /// Create an overlay image with ArUco detection visualizations
    fn create_overlay_image(
        original_image: &ImageMsg,
        processed_image: &Mat,
        detection_result: &aruco_locator::DetectionResult,
        aruco_pattern: &aruco_config::MultiArucoPattern,
    ) -> Result<ImageMsg> {
        // Use the processed (potentially undistorted) image for overlay
        let mut cv_image = processed_image.clone();

        // Generate color map from ArUco pattern config
        let predefined_colors = [
            Scalar::new(0.0, 0.0, 255.0, 0.0),   // Red
            Scalar::new(0.0, 255.0, 0.0, 0.0),   // Green
            Scalar::new(255.0, 0.0, 0.0, 0.0),   // Blue
            Scalar::new(0.0, 255.0, 255.0, 0.0), // Cyan
            Scalar::new(255.0, 0.0, 255.0, 0.0), // Magenta
            Scalar::new(255.0, 255.0, 0.0, 0.0), // Yellow
        ];

        let color_map: std::collections::HashMap<String, Scalar> = aruco_pattern
            .marker_ids
            .iter()
            .enumerate()
            .map(|(i, &id)| {
                let color = predefined_colors[i % predefined_colors.len()];
                (id.to_string(), color)
            })
            .collect();

        let default_color = Scalar::new(255.0, 0.0, 255.0, 0.0); // Magenta for unknown IDs

        if detection_result.markers_found {
            // Draw detected markers using actual corner points
            for (i, &marker_id) in detection_result.marker_ids.iter().enumerate() {
                if let Some(marker) = detection_result.markers.get(i) {
                    // Get marker ID string
                    let marker_id_str = marker_id.to_string();

                    // Choose color based on marker ID
                    let color = color_map
                        .get(&marker_id_str)
                        .copied()
                        .unwrap_or(default_color);

                    // Draw marker border using actual corner points (TL, TR, BR, BL)
                    let corners = &marker.corners;
                    let mut pts = opencv::core::Vector::<opencv::core::Point>::new();
                    for corner in corners {
                        pts.push(opencv::core::Point::new(corner.x as i32, corner.y as i32));
                    }

                    // Close the polygon by adding the first point again
                    if !corners.is_empty() {
                        pts.push(opencv::core::Point::new(
                            corners[0].x as i32,
                            corners[0].y as i32,
                        ));
                    }

                    // Draw the marker border as a polyline
                    opencv::imgproc::polylines(
                        &mut cv_image,
                        &opencv::core::Vector::<opencv::core::Vector<opencv::core::Point>>::from_iter(vec![pts]),
                        false, // isClosed=false (we manually closed it)
                        color,
                        3, // thickness
                        LINE_8,
                        0,
                    )?;

                    // Calculate centroid for label positioning
                    let centroid_x = (corners.iter().map(|p| p.x).sum::<f32>() / 4.0) as i32;
                    let centroid_y = (corners.iter().map(|p| p.y).sum::<f32>() / 4.0) as i32;

                    // Find topmost corner for label position
                    let min_y = corners.iter().map(|p| p.y as i32).min().unwrap_or(0);
                    let label_anchor_x = centroid_x;
                    let label_anchor_y = min_y;

                    // Draw marker ID label with background
                    let label = format!("ArUco {}", marker_id);
                    let font_face = FONT_HERSHEY_SIMPLEX;
                    let font_scale = 0.8;
                    let thickness = 2;

                    let mut baseline = 0;
                    let text_size = opencv::imgproc::get_text_size(
                        &label,
                        font_face,
                        font_scale,
                        thickness,
                        &mut baseline,
                    )?;

                    // Position label above the marker if possible
                    let label_y = if label_anchor_y - 10 > text_size.height {
                        label_anchor_y - 10
                    } else {
                        centroid_y + text_size.height + 10
                    };

                    let label_x = label_anchor_x - text_size.width / 2;

                    // Draw label background
                    opencv::imgproc::rectangle(
                        &mut cv_image,
                        opencv::core::Rect::new(
                            label_x,
                            label_y - text_size.height - 5,
                            text_size.width + 10,
                            text_size.height + 10,
                        ),
                        color,
                        -1,
                        LINE_8,
                        0,
                    )?;

                    // Draw label text
                    opencv::imgproc::put_text(
                        &mut cv_image,
                        &label,
                        opencv::core::Point::new(label_x + 5, label_y),
                        font_face,
                        font_scale,
                        Scalar::new(255.0, 255.0, 255.0, 0.0), // White text
                        thickness,
                        LINE_8,
                        false,
                    )?;

                    // Draw corner points
                    let corner_radius = 6;
                    for corner in corners {
                        opencv::imgproc::circle(
                            &mut cv_image,
                            opencv::core::Point::new(corner.x as i32, corner.y as i32),
                            corner_radius,
                            color,
                            -1,
                            LINE_8,
                            0,
                        )?;
                    }

                    // Draw center point
                    opencv::imgproc::circle(
                        &mut cv_image,
                        opencv::core::Point::new(centroid_x, centroid_y),
                        corner_radius,
                        Scalar::new(255.0, 255.0, 0.0, 0.0), // Yellow center
                        -1,
                        LINE_8,
                        0,
                    )?;
                }
            }

            // Add detection count overlay
            let detection_text = format!("ArUco Markers: {}", detection_result.markers.len());
            opencv::imgproc::put_text(
                &mut cv_image,
                &detection_text,
                opencv::core::Point::new(10, 40),
                FONT_HERSHEY_SIMPLEX,
                1.2,
                Scalar::new(0.0, 255.0, 0.0, 0.0), // Green text
                3,
                LINE_8,
                false,
            )?;
        } else {
            // No detections overlay
            opencv::imgproc::put_text(
                &mut cv_image,
                "No ArUco markers detected",
                opencv::core::Point::new(10, 40),
                FONT_HERSHEY_SIMPLEX,
                1.2,
                Scalar::new(0.0, 0.0, 255.0, 0.0), // Red text
                3,
                LINE_8,
                false,
            )?;
        }

        // Convert OpenCV Mat back to ROS image
        Self::opencv_mat_to_ros_image(&cv_image, original_image)
    }

    /// Decode a CompressedImage (JPEG or PNG) into a bgr8 Image with the same header.
    fn decode_compressed(msg: &CompressedImage) -> Result<ImageMsg> {
        let buffer = opencv::core::Vector::<u8>::from_slice(&msg.data);
        let mat = opencv::imgcodecs::imdecode(&buffer, opencv::imgcodecs::IMREAD_COLOR)?;
        if mat.empty() {
            bail!("format '{}' could not be decoded", msg.format);
        }
        let header_only = ImageMsg {
            header: msg.header.clone(),
            ..Default::default()
        };
        Self::opencv_mat_to_ros_image(&mat, &header_only)
    }

    /// Convert OpenCV Mat to ROS Image message
    fn opencv_mat_to_ros_image(mat: &Mat, original_image: &ImageMsg) -> Result<ImageMsg> {
        // Ensure the image is in BGR format
        let bgr_mat = if mat.channels() == 3 {
            mat.clone()
        } else if mat.channels() == 1 {
            let mut bgr_mat = Mat::default();
            imgproc::cvt_color(mat, &mut bgr_mat, imgproc::COLOR_GRAY2BGR, 0)?;
            bgr_mat
        } else {
            bail!("Unsupported number of channels: {}", mat.channels());
        };

        // Get image data
        let height = bgr_mat.rows() as u32;
        let width = bgr_mat.cols() as u32;
        let step = (width * 3) as u32; // 3 bytes per pixel for BGR

        // Copy data from OpenCV Mat
        let data_size = (height * step) as usize;
        let mut data = vec![0u8; data_size];

        unsafe {
            let mat_data = bgr_mat.ptr(0)?;
            std::ptr::copy_nonoverlapping(mat_data, data.as_mut_ptr(), data_size);
        }

        Ok(ImageMsg {
            header: original_image.header.clone(),
            height,
            width,
            encoding: "bgr8".to_string(),
            is_bigendian: 0,
            step,
            data,
        })
    }
}

/// Main function for ROS node
pub fn run_node() -> Result<()> {
    // Initialize ROS 2
    let mut executor = Context::default_from_env()?.create_basic_executor();
    let node = executor.create_node("aruco_locator_node")?;

    // Create the node (automatically creates all its components)
    let _aruco_node = ArucoLocatorNode::new(&node)?;
    log_info!(LOGGER_NAME, "ArUco Locator node started");

    // Set up signal handling
    let running = Arc::new(AtomicBool::new(true));
    let r = running.clone();

    ctrlc::set_handler(move || {
        log_info!(
            LOGGER_NAME,
            "Received interrupt signal, shutting down gracefully..."
        );
        r.store(false, Ordering::SeqCst);
    })?;

    // Spin the executor with a timeout, checking for signals
    while running.load(Ordering::SeqCst) {
        // Spin once with a short timeout to allow checking the signal flag
        let spin_options = SpinOptions::spin_once().timeout(Duration::from_millis(100));

        let spin_results = executor.spin(spin_options);

        // Check for errors (but ignore timeout errors as they're expected)
        for err in spin_results {
            // Check if it's not a timeout error
            if !format!("{:?}", err).contains("Timeout") {
                log_error!(LOGGER_NAME, "Executor error: {err}");
                return Err(anyhow!("Failed to spin executor: {err}"));
            }
        }
    }

    log_info!(LOGGER_NAME, "ArUco Locator node shutting down");
    Ok(())
}

fn main() -> Result<()> {
    run_node()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hollow_manifest_is_the_explicit_hollow_target() {
        let target = ValidatedTarget::parse_json5(include_bytes!(
            "../../lctk_launch/config/targets/hollow_1000_aruco_4_v1.json5"
        ))
        .unwrap();
        assert_eq!(target.target_id(), "hollow_1000_aruco_4");
        assert_eq!(target.fiducial().marker_ids, vec![696, 64, 306, 195]);
    }

    #[test]
    fn identity_publisher_is_relative_reliable_and_latched() {
        let options = target_identity_publisher_options();
        assert_eq!(options.topic, TARGET_IDENTITY_TOPIC);
        assert!(!options.topic.starts_with('/'));
        assert_eq!(options.qos.history, QoSHistoryPolicy::KeepLast { depth: 1 });
        assert_eq!(options.qos.reliability, QoSReliabilityPolicy::Reliable);
        assert_eq!(options.qos.durability, QoSDurabilityPolicy::TransientLocal);
    }
}
