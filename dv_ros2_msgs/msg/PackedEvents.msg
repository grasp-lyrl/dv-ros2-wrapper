# Stamp of the FIRST event, in the same camera clock as EventArray.events[].ts.
std_msgs/Header header
uint32 height
uint32 width
# One word per event. Bits 0..9 x, 10..19 y, 20 polarity,
# 21..31 elapsed microseconds since previous event (zero for first).
# Start a new message for gaps above 2047 us. Each message stands alone.
uint32[] words
