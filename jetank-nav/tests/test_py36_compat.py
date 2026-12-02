"""Stops PC-only Python features reaching the Jetson Nano's Python 3.6."""
import ast
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BANNED_MODULES = {"dataclasses", "graphlib", "zoneinfo", "tomllib", "importlib.metadata"}
BANNED_ATTRIBUTES = {("asyncio", "run"), ("time", "time_ns"), ("time", "perf_counter_ns"),
                     ("math", "dist"), ("math", "prod"), ("math", "isqrt"),
                     ("functools", "cache"), ("statistics", "fmean")}
BANNED_METHODS = {"removeprefix", "removesuffix"}


def python_files():
    for folder, _, names in os.walk(ROOT):
        for name in names:
            if name.endswith(".py"):
                yield os.path.join(folder, name)


def problems_in(path):
    with open(path, encoding="utf-8") as handle:
        tree = ast.parse(handle.read())
    for node in ast.walk(tree):
        if isinstance(node, (ast.NamedExpr,)):
            yield node.lineno, "walrus operator needs 3.8"
        elif isinstance(node, (ast.FunctionDef, ast.Lambda)) and node.args.posonlyargs:
            yield getattr(node, "lineno", 0), "positional-only parameters need 3.8"
        elif isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name in BANNED_MODULES:
                    yield node.lineno, "module {} is not in 3.6".format(alias.name)
        elif isinstance(node, ast.ImportFrom):
            if node.module in BANNED_MODULES:
                yield node.lineno, "module {} is not in 3.6".format(node.module)
            if node.module == "__future__" and any(a.name == "annotations" for a in node.names):
                yield node.lineno, "__future__.annotations needs 3.7"
        elif isinstance(node, ast.Attribute):
            if node.attr in BANNED_METHODS:
                yield node.lineno, "{} needs 3.9".format(node.attr)
            if isinstance(node.value, ast.Name) and (node.value.id, node.attr) in BANNED_ATTRIBUTES:
                yield node.lineno, "{}.{} is not in 3.6".format(node.value.id, node.attr)


class Py36CompatTest(unittest.TestCase):
    # The checker itself uses AST nodes that only exist on 3.8+, so it runs on the PC.
    @unittest.skipIf(sys.version_info < (3, 8), "checker needs Python 3.8+")
    def test_sources_avoid_features_newer_than_3_6(self):
        found = []
        for path in python_files():
            for line, message in problems_in(path):
                found.append("{}:{}: {}".format(os.path.relpath(path, ROOT), line, message))
        self.assertEqual(found, [])


if __name__ == "__main__":
    unittest.main()
