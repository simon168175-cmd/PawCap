"""CPU reference for the two-cat prototype's voting and frame confirmation."""

from math import hypot, isfinite


def normalize(vector):
    length = hypot(*vector)
    if not isfinite(length) or length <= 1e-8:
        raise ValueError("Expected a finite, nonzero embedding")
    return [value / length for value in vector]


def match(query, gallery):
    """Compare a crop with two labeled groups of reference embeddings."""
    if len(gallery) != 2:
        raise ValueError("This prototype expects two registered cats")
    query = normalize(query)
    scores = []
    best = {}
    for label, examples in gallery.items():
        if not examples:
            raise ValueError("Each cat needs reference images")
        for sample in examples:
            if len(sample) != len(query):
                raise ValueError("Embedding lengths differ")
            similarity = sum(a * b for a, b in zip(query, normalize(sample)))
            scores.append((label, similarity))
            best[label] = max(best.get(label, -1), similarity)

    winner, other = sorted(best, key=best.get, reverse=True)
    nearest = sorted(scores, key=lambda pair: pair[1], reverse=True)[:5]
    votes = sum(label == winner for label, _ in nearest)
    if votes < 3 or best[winner] - best[other] < 0.06:
        return None
    return winner


def overlap(a, b):
    """Intersection over union of two (left, top, right, bottom) boxes."""
    width = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    intersection = width * height
    union = sum((x2 - x1) * (y2 - y1) for x1, y1, x2, y2 in (a, b)) - intersection
    return intersection / union if union > 0 else 0


def confirm(previous, current):
    """Each observation is (timestamp in seconds, bounding box, candidate)."""
    if previous is None:
        return None
    time, box, candidate = current
    last_time, last_box, last_candidate = previous
    if candidate != last_candidate or not 0 < time - last_time < 3.5:
        return None
    return candidate if overlap(box, last_box) > 0.45 else None
