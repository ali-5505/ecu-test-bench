import csv
from pathlib import Path

# Every test result gets written here so failures can be reviewed after a run
RESULTS_FILE = Path(__file__).resolve().parent.parent / "results" / "test_results.csv"
_rows = []


def pytest_runtest_logreport(report):
    # Record the outcome of each test's main phase (or a setup failure)
    if report.when == "call" or (report.when == "setup" and report.outcome != "passed"):
        _rows.append({
            "test": report.nodeid.split("::", 1)[-1],
            "outcome": report.outcome,
            "duration_ms": round(report.duration * 1000, 2),
            "detail": str(report.longrepr).splitlines()[-1] if report.failed else "",
        })


def pytest_sessionfinish(session, exitstatus):
    # Write the CSV log and a one-line pass/fail summary
    RESULTS_FILE.parent.mkdir(exist_ok=True)
    with open(RESULTS_FILE, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["test", "outcome", "duration_ms", "detail"])
        writer.writeheader()
        writer.writerows(_rows)
    passed = sum(r["outcome"] == "passed" for r in _rows)
    print(f"\nSIL summary: {passed}/{len(_rows)} passed. Log: {RESULTS_FILE}")
