"""Load requirements/flight_control.yaml and evaluate acceptance limits."""

import math
from typing import Dict, List

from vnv import REQUIREMENTS_FILE
import yaml

OPS = ('<=', '>=', '==', 'between')


def load(path: str = REQUIREMENTS_FILE) -> Dict:
    with open(path) as f:
        doc = yaml.safe_load(f)
    reqs = doc.get('requirements', [])
    seen = set()
    for r in reqs:
        rid = r.get('id')
        if not rid or rid in seen:
            raise ValueError(f'missing or duplicate requirement id: {rid!r}')
        seen.add(rid)
        for field in ('text', 'method', 'set_on', 'set_at_commit'):
            if field not in r:
                raise ValueError(f'{rid}: missing field {field!r}')
        if r['method'] in ('test', 'both'):
            for field in ('metric', 'limit', 'scenario', 'controllers'):
                if field not in r:
                    raise ValueError(f'{rid}: method {r["method"]} needs {field!r}')
            if r['limit'].get('op') not in OPS:
                raise ValueError(f'{rid}: unknown limit op {r["limit"].get("op")!r}')
    return doc


def by_id(path: str = REQUIREMENTS_FILE) -> Dict[str, Dict]:
    return {r['id']: r for r in load(path)['requirements']}


def ids(path: str = REQUIREMENTS_FILE) -> List[str]:
    return [r['id'] for r in load(path)['requirements']]


def check(value, limit: Dict) -> bool:
    """Return True if `value` meets `limit` ({op, value}). NaN / None never passes."""
    if value is None:
        return False
    if isinstance(value, float) and math.isnan(value):
        return False
    op, lim = limit['op'], limit['value']
    if op == '<=':
        return value <= lim
    if op == '>=':
        return value >= lim
    if op == '==':
        return value == lim
    if op == 'between':
        lo, hi = lim
        return lo <= value <= hi
    raise ValueError(f'unknown op {op!r}')


def describe(limit: Dict) -> str:
    unit = limit.get('unit', '')
    unit = '' if unit in ('count', 'bool', 'fraction') else f' {unit}'
    if limit['op'] == 'between':
        lo, hi = limit['value']
        return f'{lo:g}..{hi:g}{unit}'
    return f'{limit["op"]} {limit["value"]:g}{unit}'
