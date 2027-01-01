# Assisted Capture

A Capture is one retained, synchronized pair of observations. A Board Placement is a distinct target position and plane orientation; several captures can describe the same placement.

Assisted mode watches synchronized LiDAR and camera observations and automatically
adds a Capture when the Calibration Target has been still long enough and represents a
new Board Placement. You review the captures in a browser before using the result.

## Run assisted mode

Validate the session and start the graph:

```bash
just check /path/to/session
just solver_mode=assisted enable_judge=false run /path/to/session
```

The `just` launch status page is at <http://localhost:8000>. Open assisted review at
<http://localhost:8080>.
For sessions with multiple LiDAR-camera pairs, the first pair uses the configured
review port and later pairs use subsequent ports; see the `review_port` setting in
[Configuration](./configuration.md).

If the sensors or recording are already publishing, start only the calibration graph:

```bash
just solver_mode=assisted enable_judge=false calibrate /path/to/session/session.yaml
```

## Capture and review

The assisted solver works from synchronized Detection Pairs. Each accepted Capture updates the Detection Buffer. Removing a Capture or loading an archive changes the same buffer, so review and publication use the estimate for its current revision.

```mermaid
flowchart TB
    subgraph Capture["Collect observations"]
        Pair["Synchronized Detection Pair"] --> Gate["Stillness and novelty checks"]
        Gate -->|Accepted| Buffer["Detection Buffer"]
        Edit["Remove Capture or load archive"] --> Buffer
    end
    subgraph Assessment["Solve and review"]
        Solve["Solve current buffer revision"] --> Estimate["Solved Estimate and Quality Verdict"]
        Estimate --> Review["Assisted review"]
    end
    Buffer --> Solve
    Evidence["Available image and point-cloud evidence"] -.-> Review
    Estimate -->|Optional manual adjustment| Publish["Publishable transform"]
    Review --> Archive["Export Detection Archive"]
    classDef lidar fill:#1d604a,stroke:#37866f,color:#fff
    classDef camera fill:#264e87,stroke:#5079b0,color:#fff
    classDef calibration fill:#874e16,stroke:#af783d,color:#fff
    classDef output fill:#4b5058,stroke:#747c88,color:#fff
    class Pair,Gate,Buffer,Edit lidar
    class Solve,Estimate,Review calibration
    class Evidence,Publish,Archive output
    style Capture fill:none,stroke:#86928d
    style Assessment fill:none,stroke:#a18f7e
```

The current buffer may have too little evidence for a numerical estimate. A retained Capture is one synchronized pair; adding more Captures from the same placement does not by itself add geometric variety.

1. Make sure both sensors see the Calibration Target and that its marker sheet is
   visible to the camera.
2. Move the target through different positions and tilts, pausing briefly at each
   placement. The page reports whether it is ready to capture and how much geometric
   variety the current Detection Buffer contains.
3. Continue until the placement coverage is adequate for your rig. A long list of
   repeated observations from one position is not a substitute for varied geometry.
4. Review each Capture and the available image and fit evidence. Evidence may be
   unavailable for an individual capture; remove captures that are visibly blurred,
   occluded, or otherwise unsuitable. Removing a Capture updates the estimate and
   Quality Verdict for the remaining buffer.
5. Save the Detection Archive, and record the session and target files used to produce
   it. Set `review_archive_path` in the session before launching the graph; its default
   is empty, and the review page does not prompt for a path.

For example:

```yaml
assisted:
  review_archive_path: $(session-dir)/out/detections.json
```

To restore a saved Detection Archive, open the menu and choose **Load archive…**
directly below **Export archive…**. Enter its path on the machine running the solver;
the configured export path is offered as a starting point. Loading replaces the
current Detection Buffer and asks for confirmation when Captures already exist.
Cancel leaves the current buffer in place.

The running solver checks the archive against its Target Definition and current
CameraInfo. A successful load refreshes the Capture list, estimate, and scene;
saved Captures may have no image or cloud evidence. The action notice explains a
rejected archive or a failed review refresh. Load only archives recorded with the
same physical sensor mounting and compatible camera settings.

A numerical estimate and its Quality Verdict answer different questions. The estimate
is the transform computed from the current Detection Buffer; the verdict describes how
well those observations constrain it. Neither replaces checking the result against the
real rig and independent observations. See the [Field Validation Runbook](./field-validation.md).

## Stillness and novelty

The stillness gate measures the position and rotation span over the configured time window. Slow drift can exceed the limit even when each individual pose change is small. The gate requires at least three synchronized pairs inside the window, which defaults to one second. If review reports `filling the window`, hold the target steady until the window fills. If it reports `too few detections`, check the two detection streams and synchronization. A longer window can help when valid pairs arrive sparsely.

Once the target is still, the novelty gate compares its position and plane tilt with the Board Placements already captured. The defaults are 5 cm and 5°. Turning the target within its plane alone does not add a new Board Placement. If the target is held still at a captured placement, move it or tilt its plane. See [Assisted capture settings](./configuration.md#assisted-capture-settings) for the window, cooldown, and novelty settings.

## Read the diversity measures

The diversity meter counts distinct Board Placements. It measures the largest angle between any two target plane normals, the spread in distance from the LiDAR, and the spread along the LiDAR Y axis. When coverage is weak, vary yaw and pitch, move the board nearer and farther, or work the sides of the field of view. The meter suggests 10 distinct placements, a 20° normal span, 1.5 m of depth range, and 1.0 m of lateral spread. These are collection targets. Use your rig's independent checks to decide whether the estimate is ready. [Diversity measures](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lctk_quality/lctk_quality/diversity.py#L29)

Camera previews have separate retention and JPEG settings. When the preview limit is reached, review can still show a valid Capture whose image has been evicted. See [review settings](./configuration.md#assisted-capture-settings).

## Choose a pairwise mode

| Mode | Capture and review |
|---|---|
| `continuous` | Solves from the latest valid Detection Pair. Use it for a quick alignment check. |
| `manual` | Retains operator-selected Captures using the interactive controller. |
| `assisted` | Retains still, novel observations and serves browser review. The manual controller can also attach. |

## Network access

The review page has no authentication and defaults to listening on `127.0.0.1`, so it
is available only on the machine running LCTK. If you change `review_bind_host` to
allow access from another machine, anyone who can reach that port can view captures
and calibration results, load Detection Archives, and trigger configured exports.
Use only a network you trust. The setting is under the session's optional `assisted:` section; see
[Configuration](./configuration.md).

## Export

The review page can save a Detection Archive and, when configured, export to an
Autoware calibration YAML. Add these fields to the session's `assisted:` section
(alongside `review_archive_path` if you use it), using the existing target file and
the frame entries for your rig:

```yaml
assisted:
  export_autoware_target: /path/to/sensor_kit_calibration.yaml
  export_camera_frame: camera0/camera_link
  export_lidar_frame: velodyne_top_base_link
```

The LiDAR entry must already exist in the YAML. The review page previews the values and asks for confirmation before writing. If the buffer or reviewed transform changes after preview, generate the diff again before confirming. See [Exporting to Autoware](./autoware-export.md) for file requirements and verification. [Preview confirmation check](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lidar_to_camera_solver/lidar_to_camera_solver/review_server.py#L696)
