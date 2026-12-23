# D07: ROS 2 Middleware

## Decision

Use Cyclone DDS (`rmw_cyclonedds_cpp`) with ROS 2 Jazzy on every machine.

## Rationale

- With the default setup, a listener on the development laptop received nothing from a local talker. The same test passed after changing to Cyclone DDS with localhost discovery.
- Laptop and Pi exchange messages in both directions over Wi-Fi.

## Alternatives considered

- Default Fast DDS.
- Zenoh (`rmw_zenoh_cpp`).

## Consequences

Every machine needs the same middleware setting. See the [software setup](../../software/README.md).

## Validation required

- LiDAR and camera topic rates over Wi-Fi.

## Status

Selected. Basic laptop to Pi communication confirmed.
