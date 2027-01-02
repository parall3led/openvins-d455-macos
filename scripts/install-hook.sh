#!/usr/bin/env bash
# Run once per clone: every `git push` then runs scripts/check.sh first.
set -euo pipefail
cd "$(dirname "$0")/.."
hook="$(git rev-parse --git-path hooks)/pre-push"
if [ -e "$hook" ] && ! grep -q scripts/check.sh "$hook"; then
  echo "There is already a different pre-push hook at $hook. Leaving it alone." >&2
  exit 1
fi
mkdir -p "$(dirname "$hook")"
printf '#!/usr/bin/env bash\nexec "$(git rev-parse --show-toplevel)/scripts/check.sh"\n' > "$hook"
chmod +x "$hook"
echo "Installed. Pushes from this clone now run scripts/check.sh."
