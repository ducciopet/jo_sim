#!/bin/bash
# Guarded deletes for the drivers (added after the incident of 26/11/2026, when 'rm -rf $B/coda/<w>_stereo' followed the bags/coda symlink onto the NAS).
# safe_rm: resolves every target with realpath (symlinks followed) and REFUSES (logs, skips) anything under the NAS mount or outside the local scratch roots.
# safe_rm_tmp: removes only a regular, non-symlink file whose name ends in .tmp (the temporary copies the archive steps create next to their destination, on the NAS included).
SAFE_RM_ROOTS=("$HOME/sins_baselines/bags" "$HOME/sins_baselines/_scratch" "/tmp")
safe_rm() {
  local t r root ok
  for t in "$@"; do
    r=$(realpath -m -- "$t") || continue
    case "$r" in /mnt/konstanz/*|/mnt/konstanz) echo "safe_rm REFUSED (NAS): $t -> $r" >&2; continue;; esac
    ok=0; for root in "${SAFE_RM_ROOTS[@]}"; do case "$r" in "$root"/*) ok=1;; esac; done
    [ $ok = 1 ] || { echo "safe_rm REFUSED (outside local roots): $t -> $r" >&2; continue; }
    rm -rf -- "$r"
  done
}
safe_rm_tmp() {
  local t
  for t in "$@"; do
    [ -e "$t" ] || continue
    if [ -f "$t" ] && [ ! -L "$t" ] && [[ "$t" == *.tmp ]]; then rm -f -- "$t"; else echo "safe_rm_tmp REFUSED: $t" >&2; fi
  done
}
