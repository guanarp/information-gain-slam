import math
import os
from types import SimpleNamespace

import yaml

from ig_slam_eval.eval_logger_node import (
    compute_observed_area_m2,
    create_unique_run_dir,
    format_decision_row,
    format_sec_float,
    stamp_to_str,
    write_run_config,
)


def test_create_unique_run_dir_does_not_overwrite(tmp_path):
    run1 = create_unique_run_dir(str(tmp_path), 'house', 'nearest', 42)
    run2 = create_unique_run_dir(str(tmp_path), 'house', 'nearest', 42)
    run3 = create_unique_run_dir(str(tmp_path), 'world', 'info_gain', 7)

    assert os.path.basename(run1) == 'house_nearest_seed42_trial01'
    assert os.path.basename(run2) == 'house_nearest_seed42_trial02'
    assert os.path.basename(run3) == 'world_info_gain_seed7_trial01'
    assert run1 != run2
    assert os.path.isdir(run1)
    assert os.path.isdir(run2)


def test_compute_observed_area_m2():
    # -1 unknown, 0 free, 100 occupied -> 3 known cells * 0.05^2 = 0.0075 m^2
    known_cells, area = compute_observed_area_m2([-1, 0, -1, 100, 0, -1], 0.05)
    assert known_cells == 3
    assert math.isclose(area, 0.0075, abs_tol=1e-12)


def test_stamp_formatting():
    assert stamp_to_str(SimpleNamespace(sec=12, nanosec=34000)) == '12.000034000'
    assert stamp_to_str(SimpleNamespace(sec=0, nanosec=0)) == '0.000000000'
    assert format_sec_float(2.8) == '2.800000000'


def test_format_decision_row_and_write_run_config(tmp_path):
    row = format_decision_row(
        {
            'stamp_sec': 3.5,
            'event': 'goal_selected',
            'goal_x': 1.25,
            'goal_y': -0.5,
            'goal_yaw': 0.25,
            'latency_ms': 4.125,
        },
        fallback_stamp='0.000000000',
    )
    assert row == ['3.500000000', 'goal_selected', 1.25, -0.5, 0.25, '4.1250', '', '', '']

    cfg = {'world': 'world', 'exploration': {'policy': 'info_gain', 'experiment_duration_sec': 120.0}}
    write_run_config(str(tmp_path), cfg)
    with open(tmp_path / 'config.yaml', 'r', encoding='utf-8') as f:
        loaded = yaml.safe_load(f)
    assert loaded == cfg
