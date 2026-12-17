# Strict fixed-size POD (has_fixed_size == true) message for CycloneDDS + Iceoryx zero-copy Loaned Messages.
# IMPORTANT: Do NOT add string, std_msgs/Header, or unbounded/bounded sequences (uint8[], uint8[<=N]),
# otherwise rosidl_generator_traits::has_fixed_size<T>::value becomes false and loaning falls back to copy.

uint8 PIXEL_FORMAT_UNKNOWN = 0
uint8 PIXEL_FORMAT_MONO8   = 1
uint8 PIXEL_FORMAT_BAYRG8  = 2
uint8 PIXEL_FORMAT_BAYBG8  = 3
uint8 PIXEL_FORMAT_BAYGR8  = 4
uint8 PIXEL_FORMAT_BAYGB8  = 5

builtin_interfaces/Time stamp
uint64 seq
uint64 sdk_timestamp_100us
uint32 camera_index
uint32 width
uint32 height
uint32 step
uint32 data_size
uint8 pixel_format

# Fixed maximum raw 8-bit capacity: 1920 * 1200 = 2,304,000 bytes.
# If your camera uses a smaller max resolution (e.g. 1280*1024 = 1310720),
# you can shrink this constant and adjust config/roudi_config.toml accordingly.
uint8[2304000] data

