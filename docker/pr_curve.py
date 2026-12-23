"""Precision-recall of Sonar Context place recognition, computed with the ICRA 2023 code (tag v1.0.0)."""
import numpy as np
from scipy import spatial


def candidates(contexts, keys, exclude_recent=30):
    """(query, nearest older frame by polar key), with the same search as SonarContextManager.detectLoop."""
    out = []
    for q in range(len(contexts)):
        n = q - exclude_recent
        if n >= 1:
            out.append((q, int(spatial.KDTree(np.asarray(keys[:n])).query(keys[q], k=1)[1])))
    return out


def curve(distances, correct):
    """Precision and recall when the distance threshold grows; recall is relative to the correct candidates."""
    distances, correct = np.asarray(distances), np.asarray(correct, bool)
    order = np.argsort(distances, kind="stable")
    tp = np.cumsum(correct[order])
    precision = tp / np.arange(1, len(order) + 1)
    recall = tp / max(tp[-1], 1)
    last = np.r_[np.diff(distances[order]) > 0, True]  # equal distances are accepted together
    return precision[last], recall[last]


def recall_at_full_precision(precision, recall):
    ok = precision >= 1.0
    return float(recall[ok].max()) if ok.any() else 0.0


def precision_at_recall(precision, recall, target):
    return float(precision[np.argmax(recall >= target)])
