"""The tables in README.md and results/README.md are those of the result files."""
import json
import subprocess
import sys

from conftest import HOME


def test_tables_are_current():
    r = subprocess.run([sys.executable, str(HOME / "results/tables.py"), "--check"], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_results_of_hero_s_are_outcomes_only():
    """Its weights are not released; of it only falls, success counts and errors in the world are published."""
    rows = [r for f in (HOME / "results").glob("*.json") for r in json.loads(f.read_text()).get("rows", []) if r.get("tracker") == "hero_s"]
    allowed = {"tracker", "name", "reads_position", "clean", "train", "test", "set", "suite", "base", "runs", "finished", "fell", "failed", "failed_official", "sets", "success", "progress",
               "base_cm", "base_end_cm", "palms_cm", "palm_cm", "bodies_cm", "heading_deg", "palm_deg",
               "up", "in_place", "interval", "half_fall", "half_fall_interval", "half_fall_by_kind", "back_40"}
    assert rows and all(set(r) <= allowed and set(r.get("train", {})) <= allowed and all(set(s) <= allowed for s in r.get("sets", {}).values()) for r in rows)


def test_notice():
    """README and method say first what this is not."""
    for name in ("README.md", "docs/method.md"):
        top = " ".join((HOME / name).read_text()[:900].replace(">", " ").replace("*", "").split())
        assert "This is not the official code of the SIMON paper. It is a personal project that uses SIMON to make a heuristic tracker." in top
        assert "The official code of SIMON will be released once the review at the authors' institution is complete." in top
