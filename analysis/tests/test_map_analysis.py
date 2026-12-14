"""Synthetic Part 3 checks, independent of recorded experiments."""

from types import SimpleNamespace as NS

import numpy as np
import pytest

from analysis import analyze_maps as a


def grid(t=1, clock=None, yaw=0., x=0., y=0.):
    values = np.array([[-1, 0, 100], [25, 0, -1]], dtype=np.int8)
    q = [0., 0., np.sin(yaw/2), np.cos(yaw/2)]
    return a.Grid(values, np.array([x,y,0.,*q]), .5, round(t*a.NS), 123,
                  round((t if clock is None else clock)*a.NS))


def test_decode_and_lossless_snapshot(tmp_path, monkeypatch):
    stamp = NS(sec=1, nanosec=123)
    pose = NS(position=NS(x=2.,y=3.,z=.1), orientation=NS(x=0.,y=0.,z=0.,w=1.))
    msg = NS(header=NS(stamp=stamp,frame_id="map"), data=[-1,0,100,25,0,-1],
             info=NS(resolution=.5,width=3,height=2,origin=pose,map_load_time=stamp))
    m = a.decode(msg, 1800000000000000123, 1100000000)
    np.testing.assert_array_equal(m.data,grid().data)
    monkeypatch.setattr(a,"EXTRACT",tmp_path)
    row = a.snapshot(m,"first",1.,1.,np.array([[1.,1.,4.,0.]]),dict(policy="p",seed=42))
    assert row["delta_cells"] == 0
    with np.load(tmp_path/"p_42_first.npz", allow_pickle=False) as z:
        assert z["stamp_ns"] == 1000000123 and z["storage_ns"] == 1800000000000000123
        np.testing.assert_array_equal(z["origin"], [2,3,.1,0,0,0,1])
        np.testing.assert_array_equal(z["data"], m.data)
    msg.data.pop()
    with pytest.raises(ValueError):
        a.decode(msg, 1, 1)


def test_ros_cdr_round_trip():
    nav = pytest.importorskip("nav_msgs.msg")
    ser = pytest.importorskip("rclpy.serialization")
    msg = nav.OccupancyGrid()
    msg.header.frame_id = "map"
    msg.header.stamp.sec = 1
    msg.info.resolution = .5
    msg.info.width, msg.info.height = 3, 2
    msg.info.origin.orientation.w = 1.
    msg.data = grid().data.ravel().tolist()
    decoded = ser.deserialize_message(ser.serialize_message(msg), nav.OccupancyGrid)
    np.testing.assert_array_equal(a.decode(decoded, 1, a.NS).data, grid().data)


def test_categories_and_observed_area():
    m = grid()
    np.testing.assert_array_equal(a.categories(m.data), [[0,1,2],[3,1,0]])
    assert m.counts() == dict(unknown_cells=2, known_cells=4, free_cells=2, occupied_cells=1,
                              intermediate_cells=1, known_m2=1., free_m2=.5, occupied_m2=.25)


@pytest.mark.parametrize("yaw", [0., np.pi/2, -0.73])
def test_grid_to_world_and_inverse(yaw):
    m = grid(yaw=yaw,x=-2.,y=3.)
    cells = np.array([[0,0],[2,1],[1,0]])
    xy = m.to_map(cells+.5)
    np.testing.assert_allclose(m.to_map([0,0]), [-2,3])
    np.testing.assert_array_equal(m.cells(xy), cells)
    if yaw == np.pi/2:
        np.testing.assert_allclose(xy[0], [-2.25,3.25])


def test_image_orientation_and_extent(tmp_path, monkeypatch):
    from matplotlib.axes import Axes
    original = Axes.imshow
    calls = []

    def inspect(ax, data, **kwargs):
        image = original(ax, data, **kwargs)
        calls.append(image.origin)
        assert list(image.get_extent()) == [0,3,0,2]
        assert data[0,0] == 0 and data[1,0] == 3
        xy = ax.transData.inverted().transform(image.get_transform().transform([[.5,.5],[.5,1.5]]))
        np.testing.assert_allclose(xy, [[1.25,2.25],[1.25,2.75]])
        return image

    monkeypatch.setattr(a,"IMAGES",tmp_path)
    monkeypatch.setattr(Axes,"imshow",inspect)
    poses = np.array([[1.25,2.25,0.]])
    a.plot_maps([("Final",grid(x=1.,y=2.))],dict(policy="trial",seed=42),0.,
                np.array([1.]),poses,poses,"final")
    assert calls == ["lower"]


def test_early_stop_and_late_clock():
    items = [grid(1),grid(2),grid(31.9),grid(35),grid(35.9,36.1),grid(37)]
    selected = list(a.select(items,2,36,budget=300))
    assert [(key,t,m.stamp) for key,t,m in selected] == [
        ("first",2,2),("t030",32,31.9),("final",36,35)]
    assert [(key,t,m.stamp) for key,t,m in a.select(items,2,36,budget=30)] == [
        ("first",2,2),("final",36,35)]
    assert a.bracket(a.window(items,2,36),35.5)[1] is None


def test_events_uniform_across_trials():
    errors = np.array([
        [10.0, 0.05, 5.0, np.nan],
        [11.0, 0.10, 18.0, 0.2],
        [12.0, 0.40, 12.0, 0.75],
        [13.0, 0.25, 25.0, 0.6],
    ])
    assert list(a.events(errors)) == [
        ("position_jump_1", 2),
        ("position_jump_2", 3),
        ("peak_yaw", 3),
    ]


def test_no_post_termination_substitute():
    with pytest.raises(ValueError):
        list(a.select([grid(1),grid(4)],2,3))


def test_bracket_avoids_straddling_event():
    before,after = a.bracket([grid(1),grid(1.9,2.1),grid(3)],2.)
    assert before.stamp == 1 and after.stamp == 3


def test_overlay_inverse_transform():
    poses = np.array([[2.,4.,np.pi],[1.,3.,0.]])
    alignment = dict(initial_tx_m=2., initial_ty_m=3., initial_rotation_deg=90.)
    np.testing.assert_allclose(a.world_to_map(poses,alignment),
                               [[1,0,np.pi/2],[0,1,-np.pi/2]],atol=1e-12)


def test_categorical_comparison_excludes_outside_cells():
    before,after = grid(),grid(x=.5)
    result = a.compare(before,after)
    assert result["overlapping_centers"] == 4
    assert result["lost_known"] == 1 and result["gained_known"] == 1
    assert result["occupied_to_free"] == 1
    assert result["free_to_occupied"] == 0
