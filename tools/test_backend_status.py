"""Tests of backend_status.py: python3 -m unittest discover tools"""

import json
import pathlib
import tempfile
import unittest

import backend_status


def report(interface="pcan", device="PCAN-USB FD", date="2027-01-01", failed=()):
    adapter = {"interface": interface, "device": device, "driver": None}
    checks = ("classic_frames", "load_90")
    return {
        "format": 1,
        "date": date,
        "passed": not failed,
        "adapters": [adapter, {"interface": "kvaser", "device": "Leaf Light v2"}],
        "results": [
            {"check": c, "adapter": 0, "result": "failed" if c in failed else "passed"}
            for c in checks
        ],
    }


class Reports(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = pathlib.Path(directory.name)

    def write(self, **reports):
        for name, content in reports.items():
            path = self.directory / f"{name}.json"
            path.write_text(json.dumps(content), encoding="utf-8")

    def status(self, interface):
        table = backend_status.table(self.directory, self.directory)
        row = next(line for line in table.splitlines() if f"`{interface}`" in line)
        return row.split(" | ")[2].removesuffix(" |")

    def test_no_report_changes_nothing(self):
        self.assertEqual(self.status("pcan"), "experimental")

    def test_a_backend_is_tested_on_the_adapters_that_passed(self):
        self.write(a=report(), b=report(device="PCAN-PCIe"))
        self.assertEqual(self.status("pcan"), "tested on PCAN-PCIe, PCAN-USB FD")
        self.assertEqual(self.status("kvaser"), "tested on Leaf Light v2")
        self.assertEqual(self.status("vector"), "experimental")

    def test_the_latest_report_counts(self):
        self.write(a=report(date="2027-02-01", failed=["load_90"]), b=report())
        self.assertEqual(self.status("pcan"), "experimental")

    def test_malformed_reports_are_refused(self):
        good = report()
        for bad in (
            [],
            {**good, "format": 2},
            {**good, "date": "today"},
            {**good, "adapters": good["adapters"][:1]},
            {**good, "results": []},
            {**report(failed=["load_90"]), "passed": True},
            report(interface="pcam"),
        ):
            self.write(bad=bad)
            with self.assertRaises(ValueError):
                backend_status.read_report(self.directory / "bad.json")


if __name__ == "__main__":
    unittest.main()
