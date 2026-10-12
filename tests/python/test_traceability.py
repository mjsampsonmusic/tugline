from pathlib import Path

import traceability as tr

ROOT = Path(__file__).resolve().parents[2]

REQS = """| ID | Requirement | Hazard | Method |
|----|-------------|--------|--------|
| SR-001 | Stop for things. | HAZ-01 | Test |
| SR-002 | Slow down. | HAZ-02 | Test |
| SR-003 | Never done. | HAZ-03 | Test |
"""


def make_repo(tmp: Path, *, src: str, test: str, scn: str = "") -> Path:
    (tmp / "docs/safety").mkdir(parents=True)
    (tmp / "docs/safety/requirements.md").write_text(REQS)
    for d in ("src", "include/tugline", "tests", "scenarios"):
        (tmp / d).mkdir(parents=True, exist_ok=True)
    (tmp / "src/a.cpp").write_text(src)
    (tmp / "tests/test_a.cpp").write_text(test)
    (tmp / "scenarios/s.scn").write_text(scn)
    return tmp


def test_links_code_tests_and_scenarios(tmp_path):
    root = make_repo(
        tmp_path,
        src="// Implements: SR-001, SR-002\nint f();\n",
        test="// Verifies: SR-001\nTEST(Group, One) {}\n\nTEST_F(Fix, Two) {}\n",
        scn="name s\ncovers SR-002\n",
    )
    t = tr.build_trace(root)
    assert t.requirements["SR-001"].tests == ["Group.One"]
    assert t.requirements["SR-001"].implemented_in == ["src/a.cpp:1"]
    assert t.requirements["SR-002"].scenarios == ["s"]
    assert t.requirements["SR-002"].status == "OK"
    assert t.requirements["SR-003"].status == "NOT IMPLEMENTED"


def test_verifies_tag_applies_only_to_the_next_test(tmp_path):
    root = make_repo(
        tmp_path,
        src="// Implements: SR-001\n",
        test="// Verifies: SR-001\nTEST(G, A) {}\nTEST(G, B) {}\n",
    )
    assert tr.build_trace(root).requirements["SR-001"].tests == ["G.A"]


def test_implemented_but_untested_is_reported(tmp_path):
    root = make_repo(tmp_path, src="// Implements: SR-002\n", test="TEST(G, A) {}\n")
    t = tr.build_trace(root)
    assert t.requirements["SR-002"].status == "NOT VERIFIED"
    assert any("SR-002" in p for p in tr.problems(t))


def test_unknown_ids_are_reported(tmp_path):
    root = make_repo(
        tmp_path,
        src="// Implements: SR-099\n",
        test="// Verifies: SR-098\nTEST(G, A) {}\n",
        scn="covers SR-097\n",
    )
    unknown = tr.build_trace(root).unknown_refs
    assert len(unknown) == 3
    assert any("SR-099" in u for u in unknown)


def test_check_mode_fails_on_stale_matrix(tmp_path, capsys):
    root = make_repo(
        tmp_path,
        src="// Implements: SR-001 SR-002 SR-003\n",
        test="// Verifies: SR-001 SR-002 SR-003\nTEST(G, A) {}\n",
    )
    assert tr.main(["--root", str(root), "--check"]) == 1  # matrix not written yet
    assert tr.main(["--root", str(root), "--write"]) == 0
    assert tr.main(["--root", str(root), "--check"]) == 0
    (root / "src/a.cpp").write_text("\n// Implements: SR-001 SR-002 SR-003\n")  # the tag moves down a line
    assert tr.main(["--root", str(root), "--check"]) == 1
    assert "out of date" in capsys.readouterr().err


def test_duplicate_requirement_is_an_error():
    try:
        tr.parse_requirements(REQS + "| SR-001 | again | HAZ-01 | Test |\n")
    except ValueError as e:
        assert "SR-001" in str(e)
    else:
        raise AssertionError("expected ValueError")


def test_this_repository_is_fully_traced():
    t = tr.build_trace(ROOT)
    assert len(t.requirements) >= 20
    assert tr.problems(t) == []
