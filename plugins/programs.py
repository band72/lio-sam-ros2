"""What the plugins for sensors share: running programs, such as a sensor's driver, and Studio's folder for settings. No window here."""
import os
import signal
import subprocess
import threading
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]


def settings_folder():
    return Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "lio-sam-studio"


class Program:
    """A running program. `line` gets each line it prints, `ended` is called at the end; both in another thread.

    It ends when Studio does, also if Studio crashes: `cat` waits for the end of a pipe that only Studio holds open.
    """
    WATCHED = '{ cat; kill -TERM 0; } <&0 >/dev/null 2>&1 & "$@" </dev/null'

    def __init__(self, command, line, ended):
        # In its own group: ros2 launch leaves the driver running if only it is stopped.
        self._process = subprocess.Popen(["bash", "-c", self.WATCHED, "bash", *command], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                         stderr=subprocess.STDOUT, text=True, errors="replace", cwd=REPO,
                                         start_new_session=True)
        threading.Thread(target=self._read, args=(line, ended), daemon=True).start()

    @property
    def running(self):
        return self._process.poll() is None

    def stop(self):
        try:
            os.killpg(self._process.pid, signal.SIGTERM)
        except ProcessLookupError:  # it ended by itself
            pass

    def _read(self, line, ended):
        with self._process:
            for text in self._process.stdout:
                line(text.rstrip())
        ended()
