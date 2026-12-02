import os


def as_path_list(value):
    """camera_device_path may be a single path or a list of alternatives."""
    if isinstance(value, str):
        return [value]
    return [str(path) for path in value]


def find_existing_path(paths):
    """Return the first path that exists (a dangling symlink does not count), or None."""
    for path in paths:
        if os.path.exists(path):
            return path
    return None
