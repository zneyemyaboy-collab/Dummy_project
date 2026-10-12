"""Small UTF-8 persistent command history for the PC CLI."""

from __future__ import annotations

import os
from pathlib import Path
from typing import Iterable, List, Optional


def default_history_path() -> Path:
    local_app_data = os.environ.get("LOCALAPPDATA")
    if local_app_data:
        return Path(local_app_data) / "DummyRobotCLI" / "history.txt"
    return Path.home() / ".dummy_robot_cli_history"


class CommandHistory:
    """Bounded history with atomic best-effort persistence."""

    def __init__(self, path: Optional[Path] = None, limit: int = 200):
        self.path = Path(path) if path is not None else default_history_path()
        self.limit = max(1, int(limit))

    def load(self) -> List[str]:
        try:
            lines = self.path.read_text(encoding="utf-8").splitlines()
        except (OSError, UnicodeError):
            return []
        return self._clean(lines)[-self.limit:]

    def save(self, commands: Iterable[str]) -> bool:
        values = self._clean(commands)[-self.limit:]
        temporary = self.path.with_name(self.path.name + ".tmp")
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary.write_text(
                "".join(value + "\n" for value in values),
                encoding="utf-8",
            )
            os.replace(str(temporary), str(self.path))
            return True
        except OSError:
            try:
                temporary.unlink()
            except OSError:
                pass
            return False

    @staticmethod
    def _clean(commands: Iterable[str]) -> List[str]:
        result = []
        for command in commands:
            value = str(command).replace("\r", " ").replace("\n", " ").strip()
            if not value:
                continue
            if result and result[-1] == value:
                continue
            result.append(value)
        return result

