"""Small integration fixtures for the actual constructive graph.

These exercise transaction semantics, not physical assembly acceptance. They
do not construct CAD, enumerate assembly pairs, or run in product builds.
"""
import unittest

from cybrgeo.interface_graph import BudgetExceeded, Feature, Interface, InterfaceGraph


class GraphIntegrationContract(unittest.TestCase):
    def test_local_change_reuses_unrelated_output(self):
        calls = []

        def output(name, dependency):
            def build(values):
                calls.append(name)
                return (name, values[dependency], object())
            return Feature((dependency,), build)

        graph = InterfaceGraph(
            {"left.input": Interface(1.0), "right.input": Interface(2.0)},
            {"left": output("left", "left.input"),
             "right": output("right", "right.input")},
            max_affected=1, max_edges=1,
        )
        right = graph["right"]
        calls.clear()
        receipt = graph.edit({"left.input": 3.0})
        self.assertEqual(calls, ["left"])
        self.assertEqual(receipt.rebuilt, ("left",))
        self.assertEqual(receipt.dependency_edges_visited, 1)
        self.assertIs(graph["right"], right)

    def test_failed_downstream_constructor_preserves_published_values(self):
        def terminal(values):
            if values["derived"] > 4.0:
                raise ValueError("outside this fixture's local domain")
            return values["derived"] + 1.0

        graph = InterfaceGraph(
            {"input": Interface(1.0)},
            {"derived": Feature(("input",), lambda values: 2 * values["input"]),
             "output": Feature(("derived",), terminal)},
            max_affected=2, max_edges=2,
        )
        before = graph.snapshot(("input", "derived", "output"))
        with self.assertRaisesRegex(ValueError, "local domain"):
            graph.edit({"input": 3.0})
        after = graph.snapshot(("input", "derived", "output"))
        self.assertEqual(after[0], before[0])
        self.assertEqual(dict(after[1]), dict(before[1]))

    def test_closure_budget_rejects_before_native_callback_work(self):
        calls = []

        def build(values):
            calls.append("builder")
            return values["input"]

        graph = InterfaceGraph(
            {"input": Interface(1.0)},
            {"first": Feature(("input",), build),
             "second": Feature(("input",), build)},
            max_affected=1, max_edges=2,
        )
        calls.clear()
        with self.assertRaises(BudgetExceeded):
            graph.edit({"input": 2.0})
        self.assertEqual(calls, [])
        self.assertEqual(graph.revision, 0)
        self.assertEqual(graph["input"], 1.0)


if __name__ == "__main__":
    unittest.main()
