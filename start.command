#!/bin/zsh
# Double-click to open the Forge.
cd "$(dirname "$0")" || exit 1
export PATH="$HOME/.local/bin:/opt/homebrew/bin:$PATH"   # uv, for new ideas
py=.venv/bin/python; [[ -x $py ]] || py=$(command -v python3)
exec "$py" app/server.py --open
