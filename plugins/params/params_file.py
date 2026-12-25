"""Reads and changes a LIO-SAM settings file, leaving comments and everything else in it as they are."""
import os
import re
import tempfile

import yaml

from .settings import SETTINGS, parse


class ParamsError(Exception):
    pass


class ParamsFile:
    def __init__(self, path):
        self.path = path
        try:
            with open(path, encoding="utf-8-sig", newline="") as f:  # newline: keeps Windows line endings
                self.text = f.read()
            root = yaml.compose(self.text, Loader=yaml.SafeLoader)
        except (OSError, UnicodeDecodeError, yaml.YAMLError) as e:
            raise ParamsError(f"cannot read {path}: {e}") from None
        self._map = _child(_child(root, "/**"), "ros__parameters")
        if not isinstance(self._map, yaml.MappingNode) or not self._map.value:
            raise ParamsError(f"{path} is not a LIO-SAM settings file: it has no /** with ros__parameters")
        self._nodes = {}
        for key, node in self._map.value:
            if key.value in self._nodes:
                raise ParamsError(f"{path} has {key.value} twice")
            self._nodes[key.value] = node

    def texts(self, name):
        """What the file says, unchecked: a string, or a list of them. None if the setting is not in the file."""
        node = self._nodes.get(name)
        if node is None:
            return None
        return [n.value for n in node.value] if isinstance(node, yaml.SequenceNode) else str(node.value)

    def value(self, name):
        """The value in the file, or LIO-SAM's own default. Raises ValueError if it cannot work."""
        setting, text = SETTINGS[name], self.texts(name)
        if text is None:
            return setting.default
        if isinstance(text, list) != isinstance(setting.default, tuple):
            raise ValueError(f"{name} has the wrong form in the settings file")
        return parse(setting, text)

    def refused(self):
        """Names of numbers that ROS 2 refuses because of how they are written, such as 1000 instead of 1000.0."""
        bad = []
        for name, setting in SETTINGS.items():
            node, first = self._nodes.get(name), setting.default
            if isinstance(first, tuple):
                first = first[0]
            if node is None or type(first) not in (int, float):
                continue
            items = node.value if isinstance(node, yaml.SequenceNode) else [node]
            whole = [bool(re.fullmatch(r"[-+]?\d+", n.value)) for n in items if isinstance(n, yaml.ScalarNode)]
            if any(w != (type(first) is int) for w in whole):
                bad.append(name)
        return bad

    def changed(self, values):
        """The file's text with `values` ({name: value}) in it."""
        text, missing, edits = self.text, [], []
        newline = "\r\n" if "\r\n" in text else "\n"
        for name, value in values.items():
            node = self._nodes.get(name)
            if node is None:
                missing.append(name)
            else:
                start, end = node.start_mark.index, node.end_mark.index
                edits.append((start, end, " " * (start == end) + _yaml(value, newline, node)))  # start == end: "name:"
        if missing:
            key, last = self._map.value[-1]
            end = text.find("\n", last.end_mark.index)
            end = len(text) if end < 0 else end + 1
            lines = "".join(f"{' ' * key.start_mark.column}{n}: {_yaml(values[n], newline)}{newline}" for n in missing)
            edits.append((end, end, lines if end == 0 or text[end - 1] == "\n" else newline + lines))
        for start, end, new in sorted(edits, reverse=True):
            text = text[:start] + new + text[end:]
        return text

    def save(self, values, path=None):
        """Writes the file with `values` in it, to `path` if given. Never leaves half a file."""
        path = os.path.realpath(path or self.path)
        try:
            fd, part = tempfile.mkstemp(dir=os.path.dirname(path), prefix=".params-")
            try:
                with open(fd, "w", encoding="utf-8", newline="") as f:
                    f.write(self.changed(values))
                os.chmod(part, os.stat(path).st_mode & 0o777 if os.path.exists(path) else 0o644)
                os.replace(part, path)
            except BaseException:
                os.unlink(part)
                raise
        except OSError as e:
            raise ParamsError(f"cannot write {path}: {e}") from None


def _child(node, name):
    if isinstance(node, yaml.MappingNode):
        for key, value in node.value:
            if key.value == name:
                return value
    return None


def _yaml(value, newline="\n", node=None):
    if isinstance(value, tuple):
        items = [_yaml(v) for v in value]
        rows = [", ".join(items[i:i + 3]) for i in range(0, len(items), 3)]
        indent = f",{newline}" + " " * (node.start_mark.column + 2 if node else 8)
        return "[ " + indent.join(rows) + " ]"
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, float):  # ROS 2 needs a point in it: 1000 and 1e-05 are not safe
        text = repr(value)
        mantissa, e, exponent = text.partition("e")
        return text if "." in mantissa else f"{mantissa}.0{e}{exponent}"
    if isinstance(value, str):
        return value if value in SETTINGS["sensor"].choices else f'"{value}"'
    return str(value)
