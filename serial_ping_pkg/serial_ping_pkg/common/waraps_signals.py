"""The WARA-PS ``$enough`` documents an acoustic ENOUGH turns into, and the running task they name.

An acoustic ``ENOUGH`` becomes the ``signal-unit`` JSON the MQTT bridge would
deliver on ``tst/command``; ``ENOUGH_TASK`` becomes ``signal-task`` for the
task at the head of ``sensor/executing_tasks``.
"""

import json


def enough_tst_body(unit_name: str) -> dict[str, str]:
    """JSON object the MQTT bridge would deliver for a tst ``$enough``.

    Same shape as the QGIS ``signal-unit`` on ``tst/command``. No tst uuid:
    waraps_officer asks every task this vehicle is running to stop, as enough,
    and does not publish ``smarc/abort``. Raises ``ValueError`` for an empty
    unit: a signal to no unit reaches nobody.
    """
    name = str(unit_name).strip().strip('/')
    if not name:
        raise ValueError(f'enough_tst_body: unit name {unit_name!r} is empty; pass the robot_name')
    return {
        'receiver': name,
        'signal': '$enough',
        'unit': f'/{name}',
        'command': 'signal-unit',
        'sender': 'acoustic',
    }


def current_task_uuid(payload: str) -> str | None:
    """First ``task-uuid`` in a WARA-PS executing-tasks document.

    The task handler publishes that list with the running task first.
    """
    try:
        data = json.loads(payload)
    except (TypeError, ValueError):
        return None
    tasks = data
    if isinstance(data, dict):
        tasks = data.get('tasks-executing', data.get('tasks_executing'))
    if not isinstance(tasks, list) or not tasks:
        return None
    first = tasks[0]
    if not isinstance(first, dict):
        return None
    task_uuid = first.get('task-uuid')
    if not task_uuid:
        return None
    return str(task_uuid)


def enough_task_exec_body(task_uuid: str) -> dict[str, str]:
    """``signal-task`` ``$enough`` for one task. The rest of the queue stays."""
    return {
        'command': 'signal-task',
        'signal': '$enough',
        'task-uuid': str(task_uuid),
        'sender': 'acoustic',
    }
