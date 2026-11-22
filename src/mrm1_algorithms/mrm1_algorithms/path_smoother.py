"""Contoh algoritma murni: moving-average smoother untuk list titik (x, y).
Tidak ada import rclpy/rclcpp di sini -- bisa dites langsung tanpa node ROS.
"""


def smooth_path(points, window=3):
    if window < 1:
        raise ValueError('window harus >= 1')
    if len(points) < window:
        return list(points)

    smoothed = []
    half = window // 2
    for i in range(len(points)):
        lo = max(0, i - half)
        hi = min(len(points), i + half + 1)
        chunk = points[lo:hi]
        avg_x = sum(p[0] for p in chunk) / len(chunk)
        avg_y = sum(p[1] for p in chunk) / len(chunk)
        smoothed.append((avg_x, avg_y))
    return smoothed
