# A known correspondence ID with an unknown map position.
uint32 id
float64 range_m
float64 bearing_rad
# Row-major covariance of [range_m, bearing_rad].
float64[4] covariance
