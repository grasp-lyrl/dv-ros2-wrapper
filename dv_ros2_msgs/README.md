# DV ROS messages

The capture node publishes [PackedEvents](msg/PackedEvents.msg) on `events`.
Each packet can be decoded independently. The first event uses the header
timestamp. Each subsequent event adds its own microsecond delta.
See the [subscriber examples](../dv_ros2_capture/README.md#subscribing-to-events).

`Event` and `EventArray` remain available for reading older recordings.
`Trigger` represents internal and external camera signals.
