#!/usr/bin/env python3
"""Integrity manifest for generated/ (stdlib only, one implementation for every check).

  manifest.py write   <generated_dir> <project_dir>   # build.sh: SOURCES.sha256 + MANIFEST.sha256
  manifest.py verify  <generated_dir> [--project P]   # every file listed and unchanged, nothing extra;
                                                      # with --project also: sources unchanged since build

MANIFEST.sha256  sha256 of every file in generated/ (except itself), sha256sum format
SOURCES.sha256   sha256 of every source file build.sh read (three source folders + build.sh)
"""
import hashlib
import sys
from pathlib import Path

SOURCE_DIRS = ('safety_critical_dafny_supported', 'safety_critical_dafny_NOT_supported',
               'not_safety_critical')
SOURCE_FILES = ('build.sh',)
SKIP_PARTS = {'__pycache__', '.venv', 'external', '.cache', 'downloads', 'recordings', 'logs'}
SKIP_NAMES = {'.DS_Store'}
MANIFEST, SOURCES = 'MANIFEST.sha256', 'SOURCES.sha256'


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def skipped(rel):
    return bool(SKIP_PARTS & set(rel.parts)) or any(p.startswith('.venv-') for p in rel.parts) or rel.name in SKIP_NAMES or rel.suffix == '.pyc'


def tree(root):
    root = Path(root)
    return sorted(p.relative_to(root) for p in root.rglob('*')
                  if p.is_file() and not skipped(p.relative_to(root)))


def source_lines(project):
    project = Path(project)
    lines = []
    for d in SOURCE_DIRS:
        if (project / d).is_dir():
            lines += [f'{sha256(project / d / rel)}  {d}/{rel.as_posix()}' for rel in tree(project / d)]
    for f in SOURCE_FILES:
        if (project / f).is_file():
            lines.append(f'{sha256(project / f)}  {f}')
    return lines


def write(gen, project):
    gen = Path(gen)
    (gen / SOURCES).write_text('\n'.join(source_lines(project)) + '\n')
    files = [rel for rel in tree(gen) if rel.as_posix() != MANIFEST]
    (gen / MANIFEST).write_text(''.join(f'{sha256(gen / rel)}  {rel.as_posix()}\n' for rel in files))


def verify(gen, project=None):
    gen = Path(gen)
    problems = []
    mf = gen / MANIFEST
    if not mf.is_file():
        return [f'{mf} missing: generated/ was not produced by build.sh']
    listed = {}
    for line in mf.read_text().splitlines():
        digest, _, rel = line.partition('  ')
        listed[rel] = digest
    actual = {rel.as_posix() for rel in tree(gen)} - {MANIFEST}
    for rel in sorted(set(listed) - actual):
        problems.append(f'missing   {rel}')
    for rel in sorted(actual - set(listed)):
        problems.append(f'extra     {rel} (not produced by build.sh)')
    for rel in sorted(actual & set(listed)):
        if sha256(gen / rel) != listed[rel]:
            problems.append(f'modified  {rel}')
    if project is not None and not problems:
        recorded = (gen / SOURCES).read_text().splitlines()
        if recorded != source_lines(project):
            problems.append('sources changed since generated/ was built: run ./build.sh')
    return problems


def main(argv):
    if len(argv) >= 3 and argv[0] == 'write':
        write(argv[1], argv[2])
        return 0
    if len(argv) >= 2 and argv[0] == 'verify':
        project = argv[argv.index('--project') + 1] if '--project' in argv else None
        problems = verify(argv[1], project)
        for p in problems:
            print(f'[manifest] {p}', file=sys.stderr)
        if problems:
            print('[manifest] FAIL: generated/ is not what build.sh produced. Do not edit '
                  'generated/; edit the sources and run ./build.sh', file=sys.stderr)
            return 1
        print('[manifest] OK: generated/ matches MANIFEST.sha256')
        return 0
    print(__doc__, file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
