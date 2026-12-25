"""Context-local routing for the simulator's persistent configuration.

The service owns the root and seeds it, if needed, from simulation fixtures.
Construct stateful stores inside the scope, then use the same root for each
simulation request. A background worker must explicitly enter its own scope.
Use a dedicated, service-controlled directory, not a production config root.
This routes paths; it is not a filesystem sandbox for an untrusted root.
"""
from __future__ import annotations

from contextlib import contextmanager
from contextvars import ContextVar
from pathlib import Path
from threading import Thread, current_thread
from typing import Iterator, Optional, Tuple, Union

_scope: ContextVar[Optional[Tuple[Path, Thread]]] = ContextVar(
    "handlink_config_scope", default=None)


@contextmanager
def config_scope(root: Union[str, Path]) -> Iterator[Path]:
    """Route config paths to *root* in this context, without copying any files."""
    directory = Path(root).resolve()
    token = _scope.set((directory, current_thread()))
    try:
        yield directory
    finally:
        _scope.reset(token)


def current_config_root() -> Optional[Path]:
    """Return the active root, or ``None`` for normal production behavior."""
    active = _scope.get()
    # Some runtimes inherit the caller's context in new threads. Do not let
    # that implicitly authorize simulator config access in a different thread.
    if active is not None and active[1] is current_thread():
        return active[0]
    return None


def scoped_path(*parts: str, atomic: bool = False) -> Optional[Path]:
    """Return an isolated path; also check the .tmp sibling for atomic writers."""
    root = current_config_root()
    if root is None:
        return None
    candidate = root.joinpath(*parts)
    checks = (candidate, candidate.with_name(candidate.name + ".tmp")) if atomic else (candidate,)
    for path in checks:
        if not path.resolve().is_relative_to(root):
            raise ValueError(f"拟真配置路径不能越出隔离目录：{path}")
    return candidate
