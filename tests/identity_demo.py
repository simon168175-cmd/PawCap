"""Synthetic examples. Run from the repository root with python3 -m tests.identity_demo."""

from vision.identity import confirm, match

gallery = {
    "A": [(1, 0), (1, 0.1), (1, -0.1)],
    "B": [(0, 1), (0.1, 1), (-0.1, 1)],
}
first = (0.0, (0, 0, 50, 50), match((1, 0.12), gallery))
second = (0.8, (2, 1, 53, 52), match((1, 0.05), gallery))
assert confirm(first, second) == "A"
assert match((0.1, 1), gallery) == "B"
assert match((1, 1), gallery) is None
assert confirm(first, (0.8, (60, 0, 100, 45), "A")) is None
assert confirm(first, (4.0, second[1], "A")) is None
assert confirm(first, (0.8, second[1], "B")) is None
print("Two-frame match:", confirm(first, second))
