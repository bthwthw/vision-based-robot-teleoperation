import numpy as np
from tools.design_velocity_region import HOME, coeff, fk_jac, time_tradeoff


def test_tool_axis_envelope():
    _, r, j = fk_jac(HOME)
    (_, axis), _ = coeff(HOME, {"angular_mode": "single_tool_axis"})
    (_, ball), _ = coeff(HOME, {"angular_mode": "any_direction"})
    rates = np.linalg.solve(j, np.vstack((np.zeros((3, 3)), r)))
    np.testing.assert_allclose(axis, abs(rates).max(axis=1))
    np.testing.assert_allclose(ball, np.linalg.norm(rates, axis=1))
    assert np.all(axis <= ball)


def test_tradeoff_scales_the_fastest_pair():
    c = {
        "tradeoff": {"path_index": 1, "budgets_s": [0.5, 2], "selected_s": 2},
        "paths": [["start", "end"]],
        "measured": {
            "start": ([0, 0, 0], [1, 0, 0, 0], [0] * 6),
            "end": ([100, 0, 0], [2**-0.5, 2**-0.5, 0, 0], [0] * 6),
        },
    }
    result = time_tradeoff(c, [[0, 0], [100, 0], [100, 90], [0, 90]],
                           np.diag([1 / 100, 1 / 90]))
    np.testing.assert_allclose(result["fastest"]["time_s"], 1)
    selected = result["selected"]
    np.testing.assert_allclose([selected["V_mm_s"], selected["W_deg_s"], selected["peak_ratio"]],
                               [50, 45, 0.5])
    assert not result["rows"][0]["within_samples"]
