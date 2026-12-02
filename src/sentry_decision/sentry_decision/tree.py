"""Reactive behaviour tree with explicit running status and subtree halt semantics."""
from enum import Enum


class Status(Enum):
    SUCCESS = 'SUCCESS'
    FAILURE = 'FAILURE'
    RUNNING = 'RUNNING'


def validate_tree(node, conditions, actions, depth=0):
    if depth > 16 or not isinstance(node, dict) or len(node) != 1:
        raise ValueError('Tree nodes need one key; maximum depth is 16')
    kind, value = next(iter(node.items()))
    if kind in ('selector', 'sequence'):
        if not isinstance(value, list) or not value:
            raise ValueError(f'{kind} needs children')
        for child in value:
            validate_tree(child, conditions, actions, depth + 1)
    elif kind == 'condition' and value in conditions:
        return
    elif kind == 'action' and value in actions:
        return
    else:
        raise ValueError(f'Unknown {kind}: {value}')


class BehaviourTree:
    """Reactive composites re-check guards each tick; persistent progress lives on blackboard.

    An action returns RUNNING until its asynchronous work completes. A higher priority
    branch halts the previous active action. Nav2 cancellation itself is serialized by
    GoalManager; halt never assumes a cancellation acknowledgement is a terminal result.
    """
    def __init__(self, specification):
        self.specification = specification
        self.running = None
        self.status = Status.FAILURE

    def halt(self, on_halt):
        if self.running is not None:
            on_halt(self.running)
        self.running = None

    def tick(self, conditions, actions, trace, on_halt):
        selected = []

        def visit(node):
            kind, value = next(iter(node.items()))
            if kind == 'condition':
                status = Status.SUCCESS if conditions[value]() else Status.FAILURE
                trace.append(f'{value}:{status.value}')
                return status
            if kind == 'action':
                selected.append(value)
                if self.running is not None and self.running != value:
                    self.halt(on_halt)
                status = actions[value]()
                if not isinstance(status, Status):
                    raise TypeError('Actions must return Status')
                trace.append(f'{value}:{status.value}')
                self.running = value if status == Status.RUNNING else None
                return status
            for child in value:
                status = visit(child)
                if kind == 'sequence' and status != Status.SUCCESS:
                    return status
                if kind == 'selector' and status != Status.FAILURE:
                    return status
            return Status.SUCCESS if kind == 'sequence' else Status.FAILURE

        self.status = visit(self.specification)
        if not selected:
            self.halt(on_halt)
        return self.status
