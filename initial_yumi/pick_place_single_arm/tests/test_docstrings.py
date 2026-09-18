"""Regression checks for function-level documentation quality."""

import ast
from pathlib import Path
import unittest


SCRIPTS_ROOT = Path(__file__).resolve().parents[1] / "scripts"
MINIMUM_DOCSTRING_WORDS = 6
SUBSTANTIAL_FUNCTION_LINES = 8
SUBSTANTIAL_DOCSTRING_WORDS = 12


class FunctionDocstringTests(unittest.TestCase):
    """Protect the documented contract of every project function and method."""

    def test_every_function_has_a_meaningful_docstring(self) -> None:
        """Reject missing and placeholder-quality function documentation.

        The threshold intentionally permits concise documentation for trivial
        accessors while excluding labels such as ``State`` or ``Worker loop``.
        Detailed APIs additionally document arguments, returns, side effects,
        and exceptions in their source docstrings.
        """
        failures: list[str] = []
        for path in sorted(SCRIPTS_ROOT.rglob("*.py")):
            tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
            for node in ast.walk(tree):
                if not isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                    continue
                docstring = ast.get_docstring(node, clean=True)
                word_count = len(docstring.split()) if docstring else 0
                line_count = (node.end_lineno or node.lineno) - node.lineno + 1
                if word_count < MINIMUM_DOCSTRING_WORDS:
                    relative = path.relative_to(SCRIPTS_ROOT)
                    failures.append(
                        f"{relative}:{node.lineno} {node.name} "
                        f"has {word_count} documented words"
                    )
                elif (
                    line_count >= SUBSTANTIAL_FUNCTION_LINES
                    and (
                        "\n" not in docstring
                        or word_count < SUBSTANTIAL_DOCSTRING_WORDS
                    )
                ):
                    relative = path.relative_to(SCRIPTS_ROOT)
                    failures.append(
                        f"{relative}:{node.lineno} {node.name} is a "
                        f"{line_count}-line function with only a summary docstring"
                    )
        self.assertEqual([], failures, "\n".join(failures))


if __name__ == "__main__":
    unittest.main()
