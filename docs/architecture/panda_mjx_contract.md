# Panda MJX deployment contract

The deployment uses a single-task SAC checkpoint for `panda-push-cube-v3`.
The actor accepts the physical observation vector without a separate task head.
[Policy format and export](../../legacy/docs/POLICY_INFERENCE.md)

## Coordinates and observation

The diagnostic YAML declares how to map a CAD pose in camera coordinates into
policy world coordinates. Training measures the TCP at the midpoint of the
inner finger pads. Its opening feature divides the measured pad distance by
`0.085 m` and clips the value to `[0, 1]`. The physical EE proxy and camera
extrinsic have their own validation status. [ROS state contract](../ROS_STATE_ACQUISITION.md)

The `float32[39]` actor input is `[current18, previous18, goalXYZ]`. Each block
contains TCP position, opening, Object 1 position and `xyzw` quaternion, and
seven zeros for the unused Object 2 slot. Positions are in metres in policy
world coordinates. At history reset both blocks use the current observation.
The manual goal is fixed for the session.

## Output

The actor returns four normalized diagnostic values in `[-1, 1]`. The check
of the native artifact records the simulation controller and training clock.
The deployment writes the action to the logs and preview in `inference_only`
mode. [Deployment architecture](README.md)
