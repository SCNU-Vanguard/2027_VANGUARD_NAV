from concurrent.futures import Future
from types import SimpleNamespace

from sentry_decision.navigation import GoalManager


class Handle:
    accepted = True

    def __init__(self):
        self.result = Future()
        self.cancel = Future()
        self.cancel_count = 0

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.cancel_count += 1
        return self.cancel


class Client:
    def __init__(self):
        self.sent = []
        self.ready = True

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal):
        future = Future()
        self.sent.append((goal, future))
        return future


def fixture():
    client = Client()
    clock = [0.0]
    completed = []
    manager = GoalManager(client, lambda key: key,
                          lambda *key: completed.append(key) or True, lambda: clock[0])
    return manager, client, clock, completed


def test_late_acceptance_is_canceled_and_no_overlap_before_terminal_result():
    manager, client, clock, completed = fixture()
    a, b = ('OUTBOUND', 'west_lower'), ('SUPPLY', 'supply')
    manager.tick(a)
    manager.tick(b)  # Preemption while send_goal is unresolved.
    old = Handle()
    client.sent[0][1].set_result(old)
    assert old.cancel_count == 1
    assert not manager.active
    old.cancel.set_result(SimpleNamespace(goals_canceling=[1]))
    manager.tick(b)
    assert len(client.sent) == 1  # Acknowledgement alone is insufficient.
    old.result.set_result(SimpleNamespace(status=4))  # Even a racing success is obsolete.
    assert not completed
    manager.tick(b)
    assert len(client.sent) == 2


def test_stop_pending_goal_even_if_same_target_is_selected_again():
    manager, client, clock, completed = fixture()
    key = ('OUTBOUND', 'west_lower')
    manager.tick(key)
    manager.tick(None)
    manager.tick(key)
    handle = Handle()
    client.sent[0][1].set_result(handle)
    assert handle.cancel_count == 1 and not manager.active
    handle.result.set_result(SimpleNamespace(status=5))
    manager.tick(key)
    assert len(client.sent) == 2


def test_success_is_not_repeated_each_tick():
    manager, client, clock, completed = fixture()
    key = ('PATROL', 'patrol_a')
    manager.tick(key)
    handle = Handle()
    client.sent[0][1].set_result(handle)
    assert manager.active
    handle.result.set_result(SimpleNamespace(status=4))
    for _ in range(10):
        manager.tick(key)
    assert len(client.sent) == 1
    assert completed == [key]


def test_retry_backoff_and_budget():
    manager, client, clock, completed = fixture()
    key = ('SUPPLY', 'supply')
    for attempt in range(3):
        clock[0] = attempt * 3
        manager.tick(key)
        client.sent[-1][1].set_result(SimpleNamespace(accepted=False))
        manager.tick(key)
        assert len(client.sent) == attempt + 1
    clock[0] = 10
    manager.tick(key)
    assert manager.fault == 'navigation_retry_exhausted'
    assert len(client.sent) == 3
    assert manager.reset()
    manager.tick(key)
    assert len(client.sent) == 4


def test_transport_timeout_holds_until_ownership_resolved():
    manager, client, clock, completed = fixture()
    key = ('OUTBOUND', 'west_lower')
    manager.tick(key)
    clock[0] = 6
    manager.tick(key)
    assert manager.fault == 'sending_timeout'
    assert not manager.reset()
    handle = Handle()
    client.sent[0][1].set_result(handle)
    assert handle.cancel_count == 1
    handle.result.set_result(SimpleNamespace(status=5))
    assert not manager.fault


def test_goal_timeout_cancels_once_and_retries_after_terminal():
    manager, client, clock, completed = fixture()
    key = ('OUTBOUND', 'west_lower')
    manager.tick(key)
    handle = Handle()
    client.sent[0][1].set_result(handle)
    clock[0] = 91
    manager.tick(key)
    manager.tick(key)
    assert handle.cancel_count == 1
    assert not manager.active
    handle.result.set_result(SimpleNamespace(status=5))
    assert not completed
    clock[0] = 94
    manager.tick(key)
    assert len(client.sent) == 2
