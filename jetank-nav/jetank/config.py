"""Loads config/robot.json into attribute-style sections."""
import json


class ConfigError(Exception):
    pass


class Section(object):
    def __init__(self, data, path="config"):
        object.__setattr__(self, "_path", path)
        for key, value in data.items():
            if isinstance(value, dict):
                value = Section(value, path + "." + key)
            object.__setattr__(self, key, value)

    def __getattr__(self, name):
        raise ConfigError("missing config key: {}.{}".format(self._path, name))


def load_config(path):
    with open(path, encoding="utf-8") as handle:
        return Section(json.load(handle))
