from mrm1_algorithms.path_smoother import smooth_path


def test_smooth_path_passthrough_when_too_short():
    points = [(0, 0), (1, 1)]
    assert smooth_path(points, window=5) == points


def test_smooth_path_averages_window():
    points = [(0, 0), (2, 0), (4, 0)]
    result = smooth_path(points, window=3)
    assert result[1] == (2.0, 0.0)
