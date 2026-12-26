# Externally supplied perception assets

Lab-v3 ships [CAD geometry](../configs/lab_cad/manifest.json) in metres. Supply the trained weights locally. The `.gitignore` keeps all
contents of this directory private except this file.

Recommended local layout:

```text
models/
  red_cube_yoloseg_best.pt
  cuboid_yoloseg_best.pt
  red_button_yoloseg_best.pt
  window_handle_marker_yoloseg_best.pt
  hammer_body_yoloseg_best.pt
  nail_yoloseg_best.pt
  reports/
  foundationpose_weights/
    2023-10-28-18-33-37/
      model_best.pth
      config.yml
    2024-01-11-20-02-45/
      model_best.pth
      config.yml
```

Update a copied YAML configuration to point to the actual locations. FoundationPose
loads scorer/refiner configuration and checkpoint files from `weights/` under
its pinned checkout. Link or mount the configured model directory there.
The adapter verifies that the resolved files are exactly the configured files.

The Lab-v3 [registry](../configs/lab_yolo_registry.json) binds the six local
weights to task IDs, class names, CAD digests and training metrics. Run
`python3 scripts/check_lab_yolo.py` from the repository root to verify them.
Lab-v3 uses configs/lab_cad/*.obj. The standalone red_cube.obj is for legacy profiles.

## Required provenance record

For every experiment, record outside the weight file:

- asset filename and role;
- source URL, Drive location, or training run identifier;
- download/export date;
- license or redistribution status;
- YOLO architecture and Ultralytics version (`8.4.138` for legacy v7);
- FoundationPose repository commit (`a1b694b83e633c2cb6115b9063d940a687759392`);
- mesh dimensions and units—the reference cube is an ideal 4 cm cube in metres;
- SHA-256 digest.

The historical clean notebook used the Hugging Face repository
`gpue/foundationpose-weights` for FoundationPose weights. Treat that as provenance
information, not permission to redistribute; verify the upstream terms yourself.
The local red-cube checkpoint recovered on 2026-12-21 reports training run
`red_cube_yolo11n_seg_v1`, YOLO11n-seg, Ultralytics 8.4.138, class 0
`red_cube`, export timestamp 2026-09-04T13:53:30.900404Z and AGPL-3.0
in its metadata. Both local Downloads copies match SHA-256
`f87789f7e2761e8b378be698de52b57a66e259545f00e94d18a48a41c37927e2`.
Archive, metadata and local CPU inference checked. External provenance remains unverified.

## Integrity verification

On Linux or Colab:

```bash
sha256sum \
  models/*_yoloseg_best.pt \
  configs/lab_cad/*.obj \
  models/foundationpose_weights/*/model_best.pth > experiment-assets.sha256
```

Save the output with the experiment metadata, then verify later with:

```bash
sha256sum --check experiment-assets.sha256
```

Do not commit the manifest if it exposes private storage paths or proprietary asset
names. Never replace missing assets with fabricated files.
