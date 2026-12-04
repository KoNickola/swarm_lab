"""Read exact piecewise-constant schedules from trusted configuration functions."""

import ast
import inspect
from math import inf, isfinite
from textwrap import dedent


class UnsupportedSchedule(ValueError):
    """The source cannot be represented by half-open constant time intervals."""


def _intersect(first, second):
    return [(max(a, c), min(b, d)) for a, b in first for c, d in second
            if max(a, c) < min(b, d)]


def _subtract(first, second):
    result = list(first)
    for c, d in second:
        next_result = []
        for a, b in result:
            if b <= c or a >= d:
                next_result.append((a, b))
            else:
                if a < c:
                    next_result.append((a, c))
                if d < b:
                    next_result.append((d, b))
        result = next_result
    return result


def _affine(node, values):
    """Represent a permitted expression as a*t+b without executing source."""
    if isinstance(node, ast.Constant) and type(node.value) in (int, float) and isfinite(node.value):
        return 0, node.value
    if isinstance(node, ast.Name) and node.id in values:
        return values[node.id]
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.UAdd)):
        a, b = _affine(node.operand, values)
        return (-a, -b) if isinstance(node.op, ast.USub) else (a, b)
    if isinstance(node, ast.BinOp):
        a, b = _affine(node.left, values)
        c, d = _affine(node.right, values)
        if isinstance(node.op, ast.Add):
            return a + c, b + d
        if isinstance(node.op, ast.Sub):
            return a - c, b - d
        if isinstance(node.op, ast.Mult) and not a * c:
            return a * d + b * c, b * d
        if isinstance(node.op, ast.Div) and not c and d:
            return a / d, b / d
    raise UnsupportedSchedule()


def _condition(node, values):
    result = [(0, inf)]
    if isinstance(node, ast.BoolOp) and isinstance(node.op, ast.And):
        for item in node.values:
            result = _intersect(result, _condition(item, values))
        return result
    if not isinstance(node, ast.Compare):
        raise UnsupportedSchedule()
    left = node.left
    for op, right in zip(node.ops, node.comparators):
        a, b = _affine(left, values)
        c, d = _affine(right, values)
        slope, offset = a - c, b - d
        if not slope:
            if isinstance(op, ast.Lt):
                active = offset < 0
            elif isinstance(op, ast.LtE):
                active = offset <= 0
            elif isinstance(op, ast.Gt):
                active = offset > 0
            elif isinstance(op, ast.GtE):
                active = offset >= 0
            else:
                raise UnsupportedSchedule()
            bound = [(0, inf)] if active else []
        else:
            point = -offset / slope
            if not isfinite(point):
                raise UnsupportedSchedule()
            if (slope > 0 and isinstance(op, ast.Lt)) or (slope < 0 and isinstance(op, ast.Gt)):
                bound = [(0, point)] if point > 0 else []
            elif (slope > 0 and isinstance(op, ast.GtE)) or (slope < 0 and isinstance(op, ast.LtE)):
                bound = [(max(0, point), inf)]
            else:
                # Closed upper endpoints and open lower endpoints are not approximated.
                raise UnsupportedSchedule()
        result = _intersect(result, bound)
        left = right
    return result


def describe_time_function(function):
    """Return editable intervals or None; retain the callable as the runtime source."""
    if not inspect.isfunction(function) or not function.__module__.startswith(("configs.", "task_programs.")):
        return None
    try:
        definition = ast.parse(dedent(inspect.getsource(function))).body[0]
        if (not isinstance(definition, ast.FunctionDef) or len(list(ast.walk(definition))) > 1024
                or len(definition.args.args) != 1 or definition.args.vararg or definition.args.kwarg
                or definition.args.kwonlyargs or definition.decorator_list or function.__closure__):
            return None
        values = {key: (0, value) for key, value in function.__globals__.items()
                  if type(value) in (int, float) and isfinite(value)}
        values[definition.args.args[0].arg] = (1, 0)
        ranges = []
        budget = [512]

        def visit(statements, intervals, variables):
            if not intervals:
                return
            budget[0] -= 1
            if budget[0] < 0 or not statements:
                raise UnsupportedSchedule()
            statement, rest = statements[0], statements[1:]
            if isinstance(statement, ast.Expr) and isinstance(statement.value, ast.Constant) and isinstance(statement.value.value, str):
                visit(rest, intervals, variables)
            elif isinstance(statement, ast.Return):
                slope, value = _affine(statement.value, variables)
                if slope or not isfinite(value):
                    raise UnsupportedSchedule()
                ranges.extend((start, end, value) for start, end in intervals)
            elif isinstance(statement, ast.If):
                condition = _condition(statement.test, variables)
                visit(statement.body + rest, _intersect(intervals, condition), dict(variables))
                visit(statement.orelse + rest, _subtract(intervals, condition), dict(variables))
            elif isinstance(statement, ast.AugAssign) and isinstance(statement.target, ast.Name):
                expression = ast.BinOp(left=statement.target, op=statement.op, right=statement.value)
                variables[statement.target.id] = _affine(expression, variables)
                visit(rest, intervals, variables)
            elif (isinstance(statement, ast.Assign) and len(statement.targets) == 1
                  and isinstance(statement.targets[0], ast.Name)):
                variables[statement.targets[0].id] = _affine(statement.value, variables)
                visit(rest, intervals, variables)
            else:
                raise UnsupportedSchedule()

        visit(definition.body, [(0, inf)], values)
        merged = []
        for start, end, value in sorted(ranges):
            if merged and merged[-1][1] == start and merged[-1][2] == value:
                merged[-1] = (merged[-1][0], end, value)
            else:
                merged.append((start, end, value))
        if len(merged) > 1 and merged[-1][1] == inf and merged[-1][2] == 0:
            merged.pop()
        if not 1 <= len(merged) <= 128:
            return None
        return {"kind": "segments", "repeat_s": None, "segments": [
            {"start_s": start, "end_s": None if end == inf else end,
             "value": value, "ramp_s": 0, "curve": "step"}
            for start, end, value in merged]}
    except (UnsupportedSchedule, OSError, TypeError, SyntaxError, ArithmeticError, RecursionError):
        return None
