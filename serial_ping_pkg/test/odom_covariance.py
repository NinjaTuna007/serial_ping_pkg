"""A nav_msgs/Odometry pose covariance for tests, built from the horizontal accuracy it should give."""


def odom_covariance(hacc_m: float) -> list[float]:
    """Row-major 6x6 pose covariance whose x and y variances give ``hacc_m`` (0 = all zero: unknown)."""
    covariance = [0.0] * 36
    covariance[0] = covariance[7] = hacc_m * hacc_m / 2.0
    return covariance
