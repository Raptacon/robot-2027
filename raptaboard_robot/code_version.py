"""
Which code the robot has: the git branch and commit, and whether it had changes that weren't committed.

``robotpy deploy`` saves these with the code. In the simulator they come from
git itself. :class:`~raptaboard_robot.checkout.Checkout` puts them in every
checklist, so a report says which code the robot had.

Example:
    >>> from raptaboard_robot.code_version import CodeVersion
    >>> CodeVersion("main", "4a40603", changed=True).text
    'main @ 4a40603, changed'
"""

import functools
import subprocess
from dataclasses import dataclass
from pathlib import Path

HASH_LENGTH = 7
"""How much of the commit's hash to show, as git and GitHub do."""


@dataclass(frozen=True)
class CodeVersion:
    """A commit, and whether the code had changes that aren't in it.

    Attributes:
        branch: The git branch, or ``HEAD`` (git's word for it) with no branch checked out.
        commit: The commit's hash, or as much of it as is shown.
        changed: ``True`` if the code isn't exactly that commit.
    """

    branch: str
    commit: str
    changed: bool

    @property
    def text(self) -> str:
        """All of it in a few words, such as ``main @ 4a40603, changed``."""
        where = "" if self.branch == "HEAD" else f"{self.branch} @ "
        return f"{where}{self.commit[:HASH_LENGTH]}" + (", changed" if self.changed else "")


def from_deploy(data: dict[str, str]) -> CodeVersion | None:
    """Read what ``robotpy deploy`` saved.

    Args:
        data: ``deployinfo.get_deploy_data()`` on the robot.

    Returns:
        The version, or ``None`` if the code wasn't deployed from a git repository.

    Example:
        >>> from_deploy({"git-hash": "4a4060312", "git-desc": "4a40603-dirty", "git-branch": "main"}).text
        'main @ 4a40603, changed'
    """
    if not data.get("git-hash"):
        return None
    return CodeVersion(data.get("git-branch", "?"), data["git-hash"], data.get("git-desc", "").endswith("-dirty"))


def from_git(folder: Path) -> CodeVersion | None:
    """Ask git about a folder, for the simulator.

    Args:
        folder: A folder in the repository.

    Returns:
        The version, or ``None`` without git or a repository.
    """

    def git(*args: str) -> str:
        done = subprocess.run(["git", *args], cwd=folder, capture_output=True, text=True, timeout=5, check=True)
        return done.stdout.strip()

    try:
        # Only files git knows count as changes, as they do for deploy.
        changed = bool(git("status", "--porcelain", "--untracked-files=no"))
        return CodeVersion(git("rev-parse", "--abbrev-ref", "HEAD"), git("rev-parse", "HEAD"), changed)
    except (OSError, subprocess.SubprocessError):
        return None


@functools.cache
def code_version() -> CodeVersion | None:
    """The version of the code that's running, or ``None`` if it isn't known."""
    # Here, not at the top: the rest of the library can be read without WPILib.
    from wpilib import deployinfo

    data = deployinfo.get_deploy_data()  # None in the simulator
    return from_git(Path.cwd()) if data is None else from_deploy(data)
