"""Which USB port the arm is on: set SO101_PORT, or put it in a file called .so101-port in the repo folder. Never guessed."""
import os
from pathlib import Path

_FILE = Path(__file__).resolve().parents[1] / ".so101-port"
PORT = os.environ.get("SO101_PORT") or (_FILE.read_text().strip() if _FILE.exists() else "/dev/SET-SO101_PORT")
