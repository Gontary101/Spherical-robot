#!/bin/bash
# Commits and pushes the working tree every 8 minutes, for 24 hours, also while all agents pause. Stops at files over 10 MB. Log: env/save.log
cd /home/user/Spherical-robot || exit 1
for k in $(seq 180); do
  sleep 480
  [ "$(git branch --show-current)" = claude/pensive-bohr-u0sl8n ] || { echo "other branch"; exit 1; }
  python3 mk3/handoff/tools/handoff.py >/dev/null || echo "$(date -u +%T) HANDOFF.md not updated"
  [ -n "$(git status --porcelain)" ] || continue
  big=$(git ls-files -mo --exclude-standard -z | xargs -0 -r ls -ld 2>/dev/null | awk '$5 > 1e7 {print $NF}'); [ -z "$big" ] || { echo "$(date -u +%T) too large: $big"; continue; }
  git add -A && git commit -q -m "Mk3: work in progress saved

Co-Authored-By: Claude Opus 5.6 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01FVUJAdJD2h6oj6JGqR1ohR" && for n in 4 8 16 32; do git push -q origin claude/pensive-bohr-u0sl8n && break; sleep $n; done
  echo "$(date -u +%T) $(git log --oneline -1)"
done
