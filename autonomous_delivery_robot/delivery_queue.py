"""Delivery orders and the first-in, first-out delivery queue.

Plain Python (no ROS), so the logic can be unit-tested on its own.

An order means: drive to `pickup`, load the item, drive to `dropoff`, unload.
Orders are written either as text ("receiving packing Parts crate") or as JSON
({"pickup": "receiving", "dropoff": "packing", "item": "Parts crate"}).
"""
import json
import threading
from dataclasses import dataclass, field
from typing import Iterable, List, Optional

# Order states, in the order an order normally passes through them.
QUEUED = 'queued'
TO_PICKUP = 'to_pickup'
LOADING = 'loading'
TO_DROPOFF = 'to_dropoff'
UNLOADING = 'unloading'
DELIVERED = 'delivered'
FAILED = 'failed'

ACTIVE_STATES = (TO_PICKUP, LOADING, TO_DROPOFF, UNLOADING)
FINAL_STATES = (DELIVERED, FAILED)


class OrderError(ValueError):
    """An order that cannot be accepted (bad format or unknown station)."""


@dataclass
class Order:
    id: int
    pickup: str
    dropoff: str
    item: str = ''
    state: str = QUEUED
    created: float = 0.0          # times in seconds (the manager uses ROS time)
    started: Optional[float] = None
    finished: Optional[float] = None
    reason: str = ''              # why it failed, if it did

    @property
    def label(self) -> str:
        item = f' ({self.item})' if self.item else ''
        return f'#{self.id} {self.pickup} -> {self.dropoff}{item}'

    @property
    def duration(self) -> Optional[float]:
        if self.started is None or self.finished is None:
            return None
        return self.finished - self.started

    def as_dict(self) -> dict:
        return {
            'id': self.id, 'pickup': self.pickup, 'dropoff': self.dropoff,
            'item': self.item, 'state': self.state, 'reason': self.reason,
            'duration_s': None if self.duration is None else round(self.duration, 1),
        }


def parse_order_text(text: str):
    """Parse one order request -> (pickup, dropoff, item).

    Accepts JSON  {"pickup": "a", "dropoff": "b", "item": "..."}
    or text       "a b"  /  "a b some item"  /  "a -> b"  /  "a,b,item"
    """
    text = (text or '').strip()
    if not text:
        raise OrderError('empty order')
    if text.startswith(('{', '[')):
        try:
            data = json.loads(text)
        except json.JSONDecodeError as e:
            raise OrderError(f'bad JSON: {e}') from None
        if not isinstance(data, dict):
            raise OrderError('JSON order must be an object')
        pickup, dropoff = data.get('pickup'), data.get('dropoff')
        item = str(data.get('item', '') or '')
    else:
        parts = [p for p in text.replace('->', ' ').replace(',', ' ').split() if p]
        if len(parts) < 2:
            raise OrderError(f'need a pickup and a dropoff station, got "{text}"')
        pickup, dropoff, item = parts[0], parts[1], ' '.join(parts[2:])
    if not pickup or not dropoff:
        raise OrderError('order needs both "pickup" and "dropoff"')
    return str(pickup).strip().lower(), str(dropoff).strip().lower(), item.strip()


def validate_stations(pickup: str, dropoff: str, stations: Iterable[str]) -> None:
    known = set(stations)
    for name in (pickup, dropoff):
        if name not in known:
            raise OrderError(f'unknown station "{name}" (known: {", ".join(sorted(known))})')
    if pickup == dropoff:
        raise OrderError('pickup and dropoff must be different stations')


class DeliveryQueue:
    """Thread-safe FIFO of orders. Orders run one at a time, in arrival order."""

    def __init__(self, stations: Iterable[str]):
        self.stations = list(stations)
        self._orders: List[Order] = []
        self._next_id = 1
        self._cond = threading.Condition()

    # adding ------------------------------------------------------------
    def add(self, pickup: str, dropoff: str, item: str = '', now: float = 0.0) -> Order:
        pickup, dropoff = pickup.strip().lower(), dropoff.strip().lower()
        validate_stations(pickup, dropoff, self.stations)
        with self._cond:
            order = Order(id=self._next_id, pickup=pickup, dropoff=dropoff,
                          item=item, created=now)
            self._next_id += 1
            self._orders.append(order)
            self._cond.notify_all()
            return order

    def add_text(self, text: str, now: float = 0.0) -> Order:
        return self.add(*parse_order_text(text), now=now)

    # running -----------------------------------------------------------
    def next_order(self, timeout: Optional[float] = None) -> Optional[Order]:
        """Oldest queued order (marked TO_PICKUP), or None if none came within `timeout`."""
        with self._cond:
            if not self._waiting():
                self._cond.wait(timeout)
            waiting = self._waiting()
            if not waiting:
                return None
            order = waiting[0]
            order.state = TO_PICKUP
            return order

    def set_state(self, order: Order, state: str, now: Optional[float] = None,
                  reason: str = '') -> None:
        with self._cond:
            order.state = state
            if state == TO_PICKUP and order.started is None:
                order.started = now
            if state in FINAL_STATES:
                order.finished = now
                order.reason = reason

    # looking -----------------------------------------------------------
    def _waiting(self) -> List[Order]:
        return [o for o in self._orders if o.state == QUEUED]

    def waiting(self) -> List[Order]:
        with self._cond:
            return list(self._waiting())

    def active(self) -> Optional[Order]:
        with self._cond:
            return next((o for o in self._orders if o.state in ACTIVE_STATES), None)

    def all(self) -> List[Order]:
        with self._cond:
            return list(self._orders)

    def summary(self) -> dict:
        with self._cond:
            done = [o for o in self._orders if o.state == DELIVERED]
            return {
                'queued': len(self._waiting()),
                'active': next((o.id for o in self._orders if o.state in ACTIVE_STATES), None),
                'delivered': len(done),
                'failed': sum(o.state == FAILED for o in self._orders),
                'total': len(self._orders),
            }
