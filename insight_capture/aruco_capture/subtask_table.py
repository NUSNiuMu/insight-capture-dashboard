"""The subtask list (子任务表) shared by every recording, edited on the review page.

Stored in ``<output>/_subtask_table.json``::

    {"task": "fold the towel", "subtasks": ["flatten it", "fold the left side in", ...]}

Subtask n is the n-th entry (from 1), labelled with key n on the review page:
the span from the previous node to the playhead. A recording keeps the texts
it was labelled with in its segments.json, so editing the list here changes
later labels only.
"""

import json
from pathlib import Path

from .capture import write_json

FILE = "_subtask_table.json"
MAX_SUBTASKS = 9  # keys 1-9
MAX_TEXT = 200


def empty():
    return {"task": "", "subtasks": []}


def load(root):
    path = Path(root) / FILE
    if not path.is_file():
        return empty()
    try:
        return validate(json.loads(path.read_text()))
    except (OSError, ValueError, TypeError):
        return empty()


def validate(table):
    if not isinstance(table, dict):
        raise ValueError("子任务表须为对象")
    task = table.get("task", "")
    subtasks = table.get("subtasks", [])
    if not isinstance(task, str) or len(task.strip()) > MAX_TEXT:
        raise ValueError("任务名须为不超过 %d 字的文本" % MAX_TEXT)
    if not isinstance(subtasks, list):
        raise ValueError("subtasks 须为列表")
    if len(subtasks) > MAX_SUBTASKS:
        raise ValueError("子任务最多 %d 个（按键 1–9）" % MAX_SUBTASKS)
    texts = []
    for n, text in enumerate(subtasks, 1):
        if not isinstance(text, str) or not text.strip():
            raise ValueError("第 %d 个子任务没有名字" % n)
        if len(text.strip()) > MAX_TEXT:
            raise ValueError("第 %d 个子任务名超过 %d 字" % (n, MAX_TEXT))
        if text.strip() in texts:
            raise ValueError("子任务名重复：%s" % text.strip())
        texts.append(text.strip())
    return {"task": task.strip(), "subtasks": texts}


def save(root, table):
    table = validate(table)
    write_json(Path(root) / FILE, table)
    return table
