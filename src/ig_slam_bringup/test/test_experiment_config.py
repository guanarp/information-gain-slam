from ig_slam_bringup.experiment_config import load_experiment_config


def test_load_default_experiment_config():
    cfg = load_experiment_config()
    assert cfg['world'] == 'house'
    assert cfg['initial_pose'] == {'x': 1.0, 'y': 3.5, 'yaw': 0.0}
    exp = cfg['exploration']
    assert exp['policy_seed'] == 42
    assert exp['experiment_duration_sec'] > 0.0
    assert exp['goal_timeout_sec'] > 0.0
    assert exp['blacklist_radius_m'] > 0.0
    assert exp['blacklist_expiration_sec'] > 0.0
