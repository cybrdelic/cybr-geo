"""Typed interface inputs and transactional native feature evaluation.

The graph tracks what depends on a shared physical datum, not which B-reps
happen to exist. A feature builder is an owned, pure constructor. It receives
only its declared dependencies, and may run local constructive checks before
publication. This does not infer fit from a shape or audit the entire model.
Input/output objects must be immutable snapshots or treated as immutable
native-handle values. Never mutate a supplied OCC shape in a builder.
"""
from collections import deque
from dataclasses import dataclass
from threading import RLock
from time import perf_counter_ns
from types import MappingProxyType
from typing import Callable


@dataclass(frozen=True)
class Interface:
    """One authored datum, parameter record, envelope or port."""
    value: object
    validate: Callable | None = None


@dataclass(frozen=True)
class Feature:
    """A shape, mechanism or derived interface with named dependencies."""
    reads: tuple[str, ...]
    build: Callable
    accepts: Callable | None = None  # accepts(result, read_only_dependencies)


@dataclass(frozen=True)
class EditReceipt:
    revision: int
    edited: tuple[str, ...]
    rebuilt: tuple[str, ...]
    dependency_edges_visited: int
    elapsed_ms: float


class BudgetExceeded(ValueError):
    """An edit exceeds the declared affected closure; no state was published."""


def _label(label):
    if not isinstance(label, str) or not label or label.isspace():
        raise ValueError("interface and feature names must be nonempty")


class InterfaceGraph:
    def __init__(self, interfaces, features, *, max_affected=256, max_edges=2048):
        if min(max_affected, max_edges) < 1:
            raise ValueError('Graph edit budgets must be positive')
        self.max_affected = int(max_affected)
        self.max_edges = int(max_edges)
        self._lock = RLock()
        self._building = False
        self._revision = 0
        self._interfaces = dict(interfaces)
        self._features = dict(features)
        if self._interfaces.keys() & self._features.keys():
            raise ValueError("interface and feature names must be disjoint")
        for label, record in self._interfaces.items():
            _label(label)
            if type(record) is not Interface:
                raise TypeError(f"{label} must use Interface")
        allowed = self._interfaces.keys() | self._features.keys()
        downstream = {name: [] for name in allowed}
        indegree = {}
        for label, node in self._features.items():
            _label(label)
            if (type(node) is not Feature or type(node.reads) is not tuple or
                    not callable(node.build) or len(set(node.reads)) != len(node.reads)):
                raise TypeError(f"{label}: invalid feature declaration")
            for dep in node.reads:
                if dep not in allowed:
                    raise ValueError(f"{label}: unknown dependency {dep!r}")
                downstream[dep].append(label)
            indegree[label] = sum(dep in self._features for dep in node.reads)
        todo = deque(k for k, i in indegree.items() if i == 0)
        self._order = {}
        while todo:
            label = todo.popleft()
            self._order[label] = len(self._order)
            for dep in downstream[label]:
                indegree[dep] -= 1
                if indegree[dep] == 0:
                    todo.append(dep)
        if len(self._order) != len(self._features):
            raise ValueError("cyclic feature dependencies")
        self._downstream = {k: tuple(v) for k, v in downstream.items()}
        self._values = {}
        self.evaluations = []
        for label, pin in self._interfaces.items():
            self._check_input(label, pin.value)
            self._values[label] = pin.value
        for label in self._order:
            self._values[label] = self._evaluate(label, {})

    def _check_input(self, label, value):
        spec = self._interfaces[label]
        if type(value) is not type(spec.value):
            raise TypeError(f"{label}: expected {type(spec.value).__name__}")
        if spec.validate is not None and spec.validate(value) is False:
            raise ValueError(f"{label}: datum outside its declared envelope")

    def _evaluate(self, label, staged):
        node = self._features[label]
        inputs = MappingProxyType({
            d: staged[d] if d in staged else self._values[d] for d in node.reads
        })
        started = perf_counter_ns()
        output = node.build(inputs)
        if node.accepts is not None and node.accepts(output, inputs) is False:
            raise ValueError(f"{label}: derived feature did not satisfy its local contract")
        self.evaluations.append({'feature': label,
            'milliseconds': (perf_counter_ns()-started)/1e6,
            'input_names': node.reads})
        return output

    @property
    def revision(self):
        with self._lock:
            return self._revision

    def __getitem__(self, label):
        with self._lock:
            return self._values[label]

    def snapshot(self, names):
        """Capture only requested values under the same revision for handoff."""
        with self._lock:
            return self._revision, MappingProxyType({k: self._values[k] for k in names})

    def edit(self, changes, *, expected_revision=None):
        """Commit only when all affected builders and local checks succeed.

        Stable dependency order. No copies of the entire value map, no walk
        over unrelated objects, and no publisher-visible partial values.
        """
        start = perf_counter_ns()
        with self._lock:
            if self._building:
                raise RuntimeError("feature constructors cannot start an edit")
            if expected_revision is not None and expected_revision != self._revision:
                raise ValueError("stale interface revision")
            self._building = True
            try:
                return self._edit(changes, start)
            finally:
                self._building = False

    def _edit(self, changes, start):
        staged = {}
        for label, value in changes.items():
            if label not in self._interfaces:
                raise ValueError(f"{label}: only authored interfaces can be edited")
            self._check_input(label, value)
            if value != self._values[label]:
                staged[label] = value
        roots = tuple(staged)
        affected = set()
        todo = list(roots)
        edges = 0
        while todo:
            label = todo.pop()
            for nxt in self._downstream[label]:
                edges += 1
                if edges > self.max_edges:
                    raise BudgetExceeded('Dependency traversal exceeds edge budget')
                if nxt not in affected:
                    affected.add(nxt)
                    if len(affected) > self.max_affected:
                        raise BudgetExceeded('Dependency closure exceeds feature budget')
                    todo.append(nxt)
        order = tuple(sorted(affected, key=self._order.__getitem__))
        for label in order:
            staged[label] = self._evaluate(label, staged)
        if staged:
            self._values.update(staged)
            self._revision += 1
        return EditReceipt(self._revision, roots, order, edges,
                           (perf_counter_ns() - start) / 1e6)
