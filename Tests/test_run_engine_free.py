"""The engine-free runner must refuse an absent, empty, shortened or unlisted test."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

SPEC = importlib.util.spec_from_file_location("runner", Path(__file__).with_name("RunEngineFree.py"))
runner = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runner)


class Verdicts(unittest.TestCase):
    def test_counts(self):
        for text, count in (("PASS X checks=12\n", 12), ("PASS 7 checks\n", 7), ("CCD cases=396 failures=0", 396),
                            ("Ran 26 tests in 10.0s\n\nOK", 26), ("PASS tests=14 checks=900 scope=x", 900), ("PASS\n", None)):
            self.assertEqual(runner.checks(text), count)

    def test_pass_and_refusals(self):
        self.assertIsNone(runner.verdict(0, "PASS checks=12", 12))
        self.assertIsNone(runner.verdict(0, "all PASS\n", None))
        for code, text, minimum in ((1, "PASS checks=12", 12), ("timeout", "", 1), (0, "PASS checks=0", 1), (0, "PASS checks=11", 12),
                                    (0, "", 1), (0, "PASS\n", 1), (0, "", None)):
            self.assertIsNotNone(runner.verdict(code, text, minimum), (code, text, minimum))

    def test_file_list(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "Tests").mkdir()
            (root / "HostProject/Scripts").mkdir(parents=True)
            (root / "Tests/A.cpp").write_text("int main() { return 0; }\n")
            (root / "Tests/Helper.cpp").write_text("int Helper() { return 0; }\n")
            listed = {"cpp": [{"file": "Tests/A.cpp"}], "python": [], "not_run": {}}
            self.assertEqual(runner.unlisted(root, listed), [])
            self.assertEqual(runner.unlisted(root, {**listed, "cpp": []}), ["not listed: Tests/A.cpp"])
            self.assertEqual(runner.unlisted(root, {**listed, "not_run": {"Tests/B.cpp": "gone"}}), ["missing: Tests/B.cpp"])

    def test_network_result(self):
        least = {"suites": 4, "faults": 5}
        line = lambda suites, faults, failed: 'log\n' + runner.json.dumps({"suites": suites, "faults": faults, "failed": failed}) + "\n"
        self.assertIsNone(runner.network_verdict(0, line(4, 5, []), least))
        self.assertIsNone(runner.network_verdict(0, line(11, 12, []), least))
        for code, text in ((1, line(4, 5, [])), (0, line(3, 5, [])), (0, line(4, 0, [])), (0, line(4, 5, ["input"])), (0, ""), (0, "PASS\n"), (0, "{}\n")):
            self.assertIsNotNone(runner.network_verdict(code, text, least), (code, text))

    def test_network_file_that_the_runner_forgets(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "Tests/Netcode").mkdir(parents=True)
            for name in ("Known", "Forgotten"):
                (root / f"Tests/Netcode/{name}.cpp").write_text("int main() { return 0; }\n")
            (root / runner.NETWORK).write_text("SUITES = 'Known.cpp'\n")
            self.assertEqual(runner.network_files(root), [f"not in {runner.NETWORK}: Tests/Netcode/Forgotten.cpp"])


if __name__ == "__main__":
    unittest.main()
