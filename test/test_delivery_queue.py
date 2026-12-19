"""Unit tests for the delivery queue and order files (no ROS needed).

    python3 -m pytest test/
"""
import os
import sys
import threading
import time

import pytest
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from autonomous_delivery_robot import delivery_queue as dq  # noqa: E402

STATIONS = ['receiving', 'packing', 'dispatch', 'returns', 'charging']


def stations_from_config():
    with open(os.path.join(ROOT, 'config', 'stations.yaml')) as f:
        return list(yaml.safe_load(f)['stations'])


# --------------------------------------------------------------- parsing
@pytest.mark.parametrize('text, expected', [
    ('receiving packing', ('receiving', 'packing', '')),
    ('receiving packing Parts crate', ('receiving', 'packing', 'Parts crate')),
    ('Receiving -> PACKING', ('receiving', 'packing', '')),
    ('returns,dispatch,Spare battery', ('returns', 'dispatch', 'Spare battery')),
    ('{"pickup": "returns", "dropoff": "receiving", "item": "Scanner"}',
     ('returns', 'receiving', 'Scanner')),
])
def test_parse_order_text(text, expected):
    assert dq.parse_order_text(text) == expected


@pytest.mark.parametrize('text', ['', '   ', 'packing', '{"pickup": "packing"}', '{bad json',
                                  '["packing", "dispatch"]'])
def test_parse_order_text_rejects_bad_input(text):
    with pytest.raises(dq.OrderError):
        dq.parse_order_text(text)


# ------------------------------------------------------------ validation
def test_unknown_station_rejected():
    q = dq.DeliveryQueue(STATIONS)
    with pytest.raises(dq.OrderError, match='unknown station'):
        q.add('kitchen', 'packing')
    assert q.summary()['total'] == 0


def test_same_pickup_and_dropoff_rejected():
    q = dq.DeliveryQueue(STATIONS)
    with pytest.raises(dq.OrderError, match='different'):
        q.add('packing', 'packing')


# ----------------------------------------------------------------- order
def test_orders_run_first_in_first_out():
    q = dq.DeliveryQueue(STATIONS)
    a = q.add('receiving', 'packing', 'A')
    b = q.add('packing', 'dispatch', 'B')
    c = q.add_text('returns receiving C')
    assert [o.id for o in q.waiting()] == [1, 2, 3]

    for expected in (a, b, c):
        order = q.next_order(timeout=0)
        assert order is expected
        assert q.active() is order
        q.set_state(order, dq.DELIVERED, now=10.0)
        assert q.active() is None
    assert q.next_order(timeout=0) is None
    assert q.summary() == {'queued': 0, 'active': None, 'delivered': 3,
                           'failed': 0, 'total': 3}


def test_full_lifecycle_and_duration():
    q = dq.DeliveryQueue(STATIONS)
    q.add('receiving', 'packing')
    order = q.next_order(timeout=0)
    q.set_state(order, dq.TO_PICKUP, now=100.0)
    for state in (dq.LOADING, dq.TO_DROPOFF, dq.UNLOADING):
        q.set_state(order, state)
        assert q.active() is order
    q.set_state(order, dq.DELIVERED, now=175.5)
    assert order.duration == pytest.approx(75.5)
    assert order.as_dict()['duration_s'] == 75.5
    assert order.as_dict()['state'] == 'delivered'


def test_failed_order_does_not_block_the_queue():
    q = dq.DeliveryQueue(STATIONS)
    first = q.add('receiving', 'packing')
    second = q.add('packing', 'dispatch')
    q.set_state(q.next_order(timeout=0), dq.FAILED, now=1.0, reason='blocked')
    assert first.reason == 'blocked'
    assert q.next_order(timeout=0) is second
    assert q.summary()['failed'] == 1


def test_orders_added_while_running_are_queued_behind():
    q = dq.DeliveryQueue(STATIONS)
    q.add('receiving', 'packing')
    running = q.next_order(timeout=0)
    late = q.add('returns', 'dispatch')
    assert q.waiting() == [late]
    q.set_state(running, dq.DELIVERED, now=5.0)
    assert q.next_order(timeout=0) is late


def test_next_order_wakes_up_when_an_order_arrives():
    q = dq.DeliveryQueue(STATIONS)
    threading.Timer(0.2, lambda: q.add('receiving', 'packing')).start()
    start = time.monotonic()
    order = q.next_order(timeout=5.0)
    assert order is not None and order.pickup == 'receiving'
    assert time.monotonic() - start < 2.0


# ----------------------------------------------------------- config files
def test_demo_orders_use_known_stations():
    with open(os.path.join(ROOT, 'config', 'orders.yaml')) as f:
        orders = yaml.safe_load(f)['orders']
    assert len(orders) >= 2, 'the demo should show several deliveries'
    stations = stations_from_config()
    for o in orders:
        dq.validate_stations(o['pickup'], o['dropoff'], stations)


def test_charging_station_exists_for_return_home():
    assert 'charging' in stations_from_config()
