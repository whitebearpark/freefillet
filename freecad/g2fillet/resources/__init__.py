import os

ICONS = os.path.join(os.path.dirname(__file__), "icons")


def icon_path(name):
    return os.path.join(ICONS, name)
