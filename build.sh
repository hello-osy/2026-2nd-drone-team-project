#!/usr/bin/env bash
# build.sh: the ONLY way generated/ is produced.
#
#   safety_critical_dafny_supported/      .dfy only  --dafny verify--> --dafny translate py--+
#   safety_critical_dafny_NOT_supported/  hand-written, trusted (I/O shims, safety data) --copy-+--> generated/
#   not_safety_critical/                  hand-written (tracker, video, sim assets, docs) -copy-+
#
# Guards against hand edits of generated/:
#   1. "GENERATED ... DO NOT EDIT" header in every text file
#   2. files are read-only (re-applied by .githooks/post-checkout, post-merge)
#   3. MANIFEST.sha256 (+ SOURCES.sha256) written last
#   4. .githooks/pre-commit refuses commits where generated/ is edited or stale
#   5. .github/workflows/generated.yml rebuilds in CI and compares
#   6. run.sh refuses to start anything when the manifest does not match
#   7. .gitattributes marks generated/ as generated
#   8. .claude/settings.json denies Claude edits under generated/
#
# Usage: ./build.sh            (needs dafny on PATH only when .dfy files exist)
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
V=safety_critical_dafny_supported
T=safety_critical_dafny_NOT_supported
N=not_safety_critical
OUT=generated
MANIFEST_TOOL="$T/common/scripts/manifest.py"
DAFNY=${DAFNY:-dafny}
EXCLUDES=(--exclude '__pycache__/' --exclude '*.pyc' --exclude '.venv/' --exclude '.venv-*/' --exclude 'external/'
          --exclude '.cache/' --exclude 'downloads/' --exclude 'recordings/' --exclude 'logs/'
          --exclude '.DS_Store')

die() { echo "build.sh: $*" >&2; exit 1; }
mkdir -p "$V" "$T" "$N"   # git does not keep empty folders: a missing source folder means "empty"
[[ -f $MANIFEST_TOOL ]] || die "missing $MANIFEST_TOOL"

# Install the versioned git hooks once per clone.
if git rev-parse --git-dir >/dev/null 2>&1 && [[ $(git config core.hooksPath || true) != .githooks ]]; then
  git config core.hooksPath .githooks && echo '[build] git hooks enabled (.githooks/)'
fi

# Rule: the Dafny folder holds .dfy files only.
others=$(find "$V" -type f ! -name '*.dfy' ! -name '.DS_Store' | head -5)
[[ -z $others ]] || die "$V/ may contain .dfy files only, found:"$'\n'"$others"

STAGE=$(mktemp -d "$ROOT/.generated.tmp.XXXXXX")
trap 'chmod -R u+w "$STAGE" 2>/dev/null; rm -rf "$STAGE"' EXIT
OWNERS="$STAGE/.owners"          # "<output path>\t<source>" for conflict detection
: > "$OWNERS"

# ---- 1. Dafny: verify everything, then translate ----------------------------------
# No mapfile: macOS ships bash 3.2. Paths here never contain newlines.
DFY=(); while IFS= read -r f; do DFY+=("$f"); done < <(find "$V" -type f -name '*.dfy' | sort)
if (( ${#DFY[@]} )); then
  command -v "$DAFNY" >/dev/null || die "${#DFY[@]} .dfy files but '$DAFNY' not found (install Dafny 4.11.0)"
  echo "[build] dafny verify (${#DFY[@]} files)"
  "$DAFNY" verify "${DFY[@]}" || die 'verification failed: nothing generated'
  # All .dfy files of one folder form one Dafny program -> one Python package folder
  # (module SafetyCore -> SafetyCore.py, plus the _dafny / System_ runtime).
  DIRS=(); while IFS= read -r d; do DIRS+=("$d"); done < <(printf '%s\n' "${DFY[@]}" | xargs -n1 dirname | sort -u)
  for dir in "${DIRS[@]}"; do
    reldir=${dir#"$V"}; reldir=${reldir#/}; pre=${reldir:+$reldir/}
    FILES=(); while IFS= read -r f; do FILES+=("$f"); done < <(find "$dir" -maxdepth 1 -type f -name '*.dfy' | sort)
    work="$STAGE/.dafny/${pre}program"
    mkdir -p "$(dirname "$work")"
    "$DAFNY" translate py --no-verify --include-runtime --output "$work" "${FILES[@]}" >/dev/null
    pydir="$work-py"
    [[ -d $pydir ]] || die "dafny produced no $pydir"
    while IFS= read -r -d '' g; do
      grel=${g#"$pydir"/}
      [[ $grel == __main__.py || $grel == *.dtr ]] && continue
      dest="$STAGE/out/$pre$grel"
      mkdir -p "$(dirname "$dest")"; cp "$g" "$dest"
      printf '%s\t%s\n' "$pre$grel" "$dir/*.dfy" >> "$OWNERS"
    done < <(find "$pydir" -type f ! -path '*/__pycache__/*' -print0)
  done
else
  echo "[build] no .dfy files yet: skipping Dafny"
fi

# ---- 2. Hand-written trees ----------------------------------------------------------
mkdir -p "$STAGE/out"
for src in "$T" "$N"; do
  copy="$STAGE/.copy/$src"
  mkdir -p "$copy"
  rsync -a "${EXCLUDES[@]}" "$src/" "$copy/"
  while IFS= read -r -d '' g; do
    rel=${g#"$copy"/}
    printf '%s\t%s\n' "$rel" "$src/$rel" >> "$OWNERS"
  done < <(find "$copy" -type f -print0)
  cp -a "$copy/." "$STAGE/out/"
done
dups=$(cut -f1 "$OWNERS" | sort | uniq -d)
[[ -z $dups ]] || die "the same output path comes from two sources:"$'\n'"$(grep -F -f <(echo "$dups") "$OWNERS")"

# ---- 3. Headers, README, manifest ---------------------------------------------------
python3 - "$STAGE/out" "$OWNERS" <<'PY'
import sys
from pathlib import Path
out, owners = Path(sys.argv[1]), dict(l.rstrip('\n').split('\t', 1) for l in open(sys.argv[2]) if l.strip())
HASH = {'.py', '.sh', '.toml', '.params', '.txt', '.cfg', '.ini', '.yaml', '.yml', '.env'}
XML = {'.md', '.sdf', '.xml', '.html', '.config', '.launch'}
SLASH = {'.c', '.cc', '.cpp', '.h', '.hpp', '.js'}
def header(src):
    return f'GENERATED by build.sh from {src} -- DO NOT EDIT. Edit the source, then run ./build.sh'
for rel, src in owners.items():
    p = out / rel
    try:
        text = p.read_text()
    except (UnicodeDecodeError, FileNotFoundError):
        continue                                   # binary (weights, images): manifest only
    lines = text.splitlines(keepends=True)
    ext = p.suffix.lower()
    if ext in XML:
        line, at = f'<!-- {header(src)} -->\n', 1 if lines and lines[0].startswith('<?xml') else 0
    elif ext in SLASH:
        line, at = f'// {header(src)}\n', 0
    elif ext in HASH or (lines and lines[0].startswith('#!')):
        line, at = f'# {header(src)}\n', 0
        while at < len(lines) and at < 2 and (lines[at].startswith('#!') or 'coding' in lines[at][:40]):
            at += 1
    else:
        continue                                   # e.g. .json: no comment syntax
    p.write_text(''.join(lines[:at] + [line] + lines[at:]))
(out / 'README_GENERATED.md').write_text(
    '# generated/ — DO NOT EDIT\n\n'
    'Everything here is produced by `./build.sh` from\n'
    '`safety_critical_dafny_supported/` (Dafny, verified), `safety_critical_dafny_NOT_supported/`\n'
    'and `not_safety_critical/`. Files are read-only and covered by `MANIFEST.sha256`;\n'
    'commits, CI and every run check it. Change the sources and rebuild instead.\n')
PY
python3 "$MANIFEST_TOOL" write "$STAGE/out" "$ROOT"

# ---- 4. Swap in atomically, then make files read-only --------------------------------
if [[ -d $OUT ]]; then
  stray=$(find "$OUT" -path '*/logs/*' -type f | head -3)
  [[ -z $stray ]] || die "logs found inside $OUT/ (would be deleted). Move them out first:"$'\n'"$stray"
  chmod -R u+w "$OUT"
  rm -rf "$OUT"
fi
mv "$STAGE/out" "$OUT"
find "$OUT" -type f -exec chmod a-w {} +
python3 "$MANIFEST_TOOL" verify "$OUT" --project "$ROOT" >/dev/null
echo "[build] OK: $(find "$OUT" -type f | wc -l) files in $OUT/ (read-only, manifest written)"
