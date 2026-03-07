std_msgs/Header header

uint16 channel_start     # ch0 (0-based)
uint16 channel_count     # C = ch1-ch0+1

uint16 samples_per_read  # N
float32 fs               # Hz (used to infer per-sample time offsets inside the packet)

# Flattened, sample-major: data[k*channel_count + c]
float32[] data