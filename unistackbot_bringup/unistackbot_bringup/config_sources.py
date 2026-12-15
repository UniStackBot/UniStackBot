"""Package discovery and traceable YAML inheritance for robot manifests."""
from copy import deepcopy
import os
from pathlib import Path
import re

import yaml


def mapping(value, field):
    if not isinstance(value, dict):
        raise ValueError(f'{field} must be a mapping')
    return value


def read_yaml(path):
    with path.open() as stream:
        return mapping(yaml.safe_load(stream), str(path))


def merge(base, patch):
    result = deepcopy(base)
    for key, value in mapping(patch, 'override').items():
        if isinstance(result.get(key), dict) and isinstance(value, dict):
            result[key] = merge(result[key], value)
        else:
            result[key] = deepcopy(value)
    return result


def source_roots():
    for start in (Path(__file__), Path.cwd()):
        for parent in (start, *start.parents):
            if parent.name == 'src':
                yield parent
                break
            if (parent / 'src').is_dir() and (parent / 'install').is_dir():
                yield parent / 'src'
                break


def package_dirs(package, share):
    if not re.fullmatch('[a-zA-Z][a-zA-Z0-9_]*', package):
        raise ValueError(f'invalid package name: {package}')
    try:
        yield Path(share(package))
    except (LookupError, ImportError, FileNotFoundError):
        pass
    for key in ('COLCON_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'AMENT_PREFIX_PATH'):
        for item in os.getenv(key, '').split(os.pathsep):
            if item:
                yield Path(item) / 'share' / package
    for src in source_roots():
        yield src / package
        yield from sorted(src.glob(f'*/{package}'))
        # Some pure CMake packages have a short directory name (e.g. bus).
        for manifest in sorted(src.glob('*/*/package.xml')):
            if f'<name>{package}</name>' in manifest.read_text():
                yield manifest.parent


def resolve_file(value, directory, share):
    if not isinstance(value, str) or not value:
        raise ValueError(f'expected a file path relative to {directory}')
    if value.startswith('package://'):
        package, _, rel = value[len('package://'):].partition('/')
        if not rel or Path(rel).is_absolute() or '..' in Path(rel).parts:
            raise ValueError(f'invalid package path: {value}')
        for root in package_dirs(package, share):
            if (root / rel).is_file():
                return (root / rel).resolve()
    else:
        path = directory / Path(value).expanduser()
        if path.is_file():
            return path.resolve()
    raise ValueError(f'file not found: {value} (from {directory})')


def discover_robots(share=None):
    packages = {}
    try:
        from ament_index_python.resources import get_resources
        for name, prefix in get_resources('unistackbot_robots').items():
            packages[name] = Path(prefix) / 'share' / name
    except (ImportError, EnvironmentError):
        pass
    for src in source_roots():
        for root in sorted(src.glob('*/unistackbot_description')):
            if (root / 'robots').is_dir():
                packages.setdefault(root.name, root)
    found = {}
    for pkg, directory in packages.items():
        if share:
            try:
                directory = Path(share(pkg))
            except (LookupError, FileNotFoundError):
                pass
        for path in sorted(directory.glob('robots/*/robot.yaml')):
            name = path.parent.name
            if name in found:
                raise ValueError(f'duplicate robot {name}: {found[name]} and {path}')
            found[name] = path.resolve()
    return found


class Sources:
    def __init__(self, share):
        self.share = share
        self.files = []

    def record(self, path):
        if str(path) not in self.files:
            self.files.append(str(path))
        return path

    def resolve(self, value, directory):
        return self.record(resolve_file(value, directory, self.share))

    def profile(self, value, directory, kind, stack=()):
        path = resolve_file(value, directory, self.share)
        if path in stack:
            raise ValueError(f'cyclic extends: {path}')
        data = read_yaml(path)
        if data.pop('schema', None) != f'unistackbot.{kind}/1':
            raise ValueError(f'{path}: invalid {kind} schema')
        if 'extends' in data:
            base = self.profile(data.pop('extends'), path.parent, kind, (*stack, path))
            data = merge(base, data)
        self.record(path)
        return data
