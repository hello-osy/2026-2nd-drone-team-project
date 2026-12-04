"""Mutation test of the trusted (non-Dafny) safety Python: are the tests strong enough?

Each mutant changes one operator or constant in generated/common/src/pd_safety/<file>.py
(e.g. `<` -> `<=`, `+` -> `-`, `and` -> `or`, `1000` -> `1001`, drop a `not`). The unit,
integration and fault-injection suites then run against it. A mutant that no test notices
("survived") is code whose behaviour the tests do not pin down: review it. Some survivors are
equivalent (the change makes no observable difference) or only affect logging.

Runs on throw-away copies of generated/ and tests/ (the real tree is never touched).
  python tests/long/python_mutation.py [--workers 3] [--files core messages supervisor ...]
"""
import argparse
import ast
import copy
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
PKG = Path('generated/common/src/pd_safety')
DEFAULT_FILES = ['core', 'messages', 'supervisor', 'config', 'px4', 'link', 'preflight']
SUITES = ['unit', 'integration', 'fault_injection']     # fastest first, stop at first failure

CMP = {ast.Lt: ast.LtE, ast.LtE: ast.Lt, ast.Gt: ast.GtE, ast.GtE: ast.Gt,
       ast.Eq: ast.NotEq, ast.NotEq: ast.Eq, ast.Is: ast.IsNot, ast.IsNot: ast.Is,
       ast.In: ast.NotIn, ast.NotIn: ast.In}
BIN = {ast.Add: ast.Sub, ast.Sub: ast.Add, ast.Mult: ast.Div, ast.Div: ast.Mult,
       ast.FloorDiv: ast.Mult, ast.Mod: ast.FloorDiv}


def docstring_ids(tree):
    ids = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.FunctionDef, ast.ClassDef, ast.AsyncFunctionDef)):
            if node.body and isinstance(node.body[0], ast.Expr) and isinstance(node.body[0].value, ast.Constant):
                ids.add(id(node.body[0].value))
    return ids


def sites(tree):
    """Every (node, kind, detail) that can be mutated, in a stable order."""
    skip = docstring_ids(tree)
    out = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Compare):
            for i, op in enumerate(node.ops):
                if type(op) in CMP:
                    out.append((node, 'cmp', i))
        elif isinstance(node, ast.BinOp) and type(node.op) in BIN:
            out.append((node, 'bin', None))
        elif isinstance(node, ast.AugAssign) and type(node.op) in BIN:
            out.append((node, 'aug', None))
        elif isinstance(node, ast.BoolOp):
            out.append((node, 'bool', None))
        elif isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.Not):
            out.append((node, 'not', None))
        elif (isinstance(node, ast.Constant) and id(node) not in skip and type(node.value) in (int, float)
              and not isinstance(node.value, bool)):
            out.append((node, 'num', None))
        elif isinstance(node, ast.Constant) and isinstance(node.value, bool):
            out.append((node, 'boolconst', None))
    return out


class DropNot(ast.NodeTransformer):
    def __init__(self, target):
        self.target = target

    def visit_UnaryOp(self, node):
        self.generic_visit(node)
        return node.operand if node is self.target else node


def make_mutant(src, index):
    tree = ast.parse(src)
    node, kind, detail = sites(tree)[index]
    line = node.lineno
    if kind == 'cmp':
        old = type(node.ops[detail]).__name__
        node.ops[detail] = CMP[type(node.ops[detail])]()
        desc = f'{old} -> {type(node.ops[detail]).__name__}'
    elif kind in ('bin', 'aug'):
        old = type(node.op).__name__
        node.op = BIN[type(node.op)]()
        desc = f'{old} -> {type(node.op).__name__}'
    elif kind == 'bool':
        old = type(node.op).__name__
        node.op = ast.Or() if isinstance(node.op, ast.And) else ast.And()
        desc = f'{old} -> {type(node.op).__name__}'
    elif kind == 'not':
        tree = DropNot(node).visit(tree)
        desc = 'drop not'
    elif kind == 'num':
        old = node.value
        node.value = (old + 1) if isinstance(old, int) else (old * 1.5 if old else 1.0)
        desc = f'{old!r} -> {node.value!r}'
    else:
        node.value = not node.value
        desc = f'{not node.value} -> {node.value}'
    ast.fix_missing_locations(tree)
    return ast.unparse(tree), line, f'{kind}: {desc}'


def run_tests(work, timeout):
    env = {**os.environ, 'PYTHONPATH': str(work / 'generated/common/src'), 'PYTHONDONTWRITEBYTECODE': '1'}
    t0 = time.monotonic()
    for suite in SUITES:
        try:
            r = subprocess.run([sys.executable, '-m', 'unittest', 'discover', '-f', '-s',
                                str(work / 'tests' / suite), '-p', 'test_*.py'],
                               cwd=work, env=env, capture_output=True, text=True, timeout=timeout)
        except subprocess.TimeoutExpired:
            return 'killed', f'{suite}: timeout', time.monotonic() - t0
        if r.returncode != 0:
            fail = [l for l in r.stderr.splitlines() if l.startswith(('FAIL:', 'ERROR:'))][:1]
            return 'killed', f'{suite}: {fail[0] if fail else "error"}', time.monotonic() - t0
    return 'survived', '', time.monotonic() - t0


def new_workdir(root, n):
    work = root / f'w{n}'
    shutil.copytree(REPO / 'generated', work / 'generated')
    shutil.copytree(REPO / 'tests', work / 'tests', ignore=shutil.ignore_patterns('long', '__pycache__'))
    for p in (work / 'generated').rglob('*'):
        p.chmod(0o755 if p.is_dir() else 0o644)
    return work


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--files', nargs='*', default=DEFAULT_FILES)
    ap.add_argument('--workers', type=int, default=3)
    ap.add_argument('--timeout', type=int, default=240)
    ap.add_argument('--list', action='store_true', help='only count mutants')
    ap.add_argument('--out', default=str(REPO / 'logs' / 'experiments' / 'python_mutation'))
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    jobs = []
    for f in args.files:
        src = (REPO / PKG / f'{f}.py').read_text()
        jobs += [(f, i) for i in range(len(sites(ast.parse(src))))]
    print(f'{len(jobs)} mutants in {args.files}', flush=True)
    if args.list:
        for f in args.files:
            print(f, sum(1 for j in jobs if j[0] == f))
        return
    results = []
    with tempfile.TemporaryDirectory() as tmp:
        free = [new_workdir(Path(tmp), n) for n in range(args.workers)]
        pool_lock = __import__('threading').Lock()

        def one(job):
            fname, idx = job
            with pool_lock:
                work = free.pop()
            try:
                target = work / PKG / f'{fname}.py'
                original = (REPO / PKG / f'{fname}.py').read_text()
                mutated, line, desc = make_mutant(original, idx)
                target.write_text(mutated)
                verdict, why, secs = run_tests(work, args.timeout)
                target.write_text(original)
                code = original.splitlines()[line - 1].strip()
                return {'file': f'{fname}.py', 'line': line, 'mutation': desc, 'code': code,
                        'verdict': verdict, 'killed_by': why, 'seconds': round(secs, 1)}
            finally:
                with pool_lock:
                    free.append(work)

        t0 = time.monotonic()
        with ThreadPoolExecutor(args.workers) as ex:
            futs = [ex.submit(one, j) for j in jobs]
            for n, fut in enumerate(as_completed(futs), 1):
                r = fut.result()
                results.append(r)
                print(f'[{n}/{len(jobs)}] {r["verdict"]:8} {r["file"]}:{r["line"]} {r["mutation"]} '
                      f'({r["seconds"]}s) {r["killed_by"]}', flush=True)
                if n % 20 == 0 or n == len(jobs):
                    write(out, results, len(jobs), time.monotonic() - t0)


def write(out, results, total, secs):
    results = sorted(results, key=lambda r: (r['file'], r['line']))
    (out / 'results.json').write_text(json.dumps(results, indent=1))
    md = ['# Python mutation test (trusted bridge / supervisor)', '',
          f'{len(results)}/{total} mutants run in {secs / 3600:.1f} h', '',
          '| file | mutants | killed | survived | score |', '|---|---|---|---|---|']
    for f in sorted({r['file'] for r in results}):
        rs = [r for r in results if r['file'] == f]
        k = sum(r['verdict'] == 'killed' for r in rs)
        md.append(f'| {f} | {len(rs)} | {k} | {len(rs) - k} | {k / len(rs):.0%} |')
    k = sum(r['verdict'] == 'killed' for r in results)
    md.append(f'| **all** | {len(results)} | {k} | {len(results) - k} | {k / max(1, len(results)):.0%} |')
    md += ['', '## Survivors (review: missing test, equivalent mutant, or logging only)', '',
           '| where | mutation | code |', '|---|---|---|']
    md += [f'| {r["file"]}:{r["line"]} | {r["mutation"]} | `{r["code"][:90].replace("|", "/")}` |'
           for r in results if r['verdict'] == 'survived']
    (out / 'summary.md').write_text('\n'.join(md) + '\n')


if __name__ == '__main__':
    main()
