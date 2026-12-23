# Chassis and manipulator

Start with a [CAD assembly](cad/README.md) showing the battery, drive axles, electronics stack, sensor mounts and arm envelope. Mount the LiDAR fixed and level, and reserve space for the [arm lift](../../docs/decisions/D08-arm-lift.md). Publish [print files](prints/README.md) after checking fit.

| Measurement | Unit | Used by |
| --- | --- | --- |
| Loaded wheel travel per revolution | mm | Odometry calibration |
| Left to right drive centre spacing | mm | Initial steering model |
| LiDAR and camera offsets from base_link | mm and degrees | Sensor transforms |
| Mass and centre of gravity at maximum reach | g and mm | Stability review |

Check cable clearance through the entire arm sweep, LiDAR visibility, cooling airflow and access to the disconnect. Record the fastener sizes and insert locations for each revision.
