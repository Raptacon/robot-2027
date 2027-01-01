"""
Which code the robot has: the git branch and commit, and whether it had changes that weren't committed.

``robotpy deploy`` saves these with the code. In the simulator they come from
git itself. :class:`~raptaboard_robot.checkout.Checkout` puts them in every
checklist, so a report says which code the robot had.

Example:
    >>> from raptaboard_robot.code_version import CodeVersion
    >>> CodeVersion("main", "4a40603", changed=True, edits="3f2a1b").text
    'main @ 4a40603 (uncommitted code 3f2a1b)'
"""

import functools
import hashlib
import subprocess
from dataclasses import dataclass
from pathlib import Path

HASH_LENGTH = 7
"""How much of the commit's hash to show, as git and GitHub do."""
EDITS_LENGTH = 6
"""How much of the hash of uncommitted changes to show."""
CODE_FILES = {".py", ".json", ".yaml", ".yml", ".toml"}
"""The kinds of files on the robot that are its code and settings."""


@dataclass(frozen=True)
class CodeVersion:
    """A commit, and whether the code had changes that aren't in it.

    Attributes:
        branch: The git branch, or ``HEAD`` (git's word for it) with no branch checked out.
        commit: The commit's hash, or as much of it as is shown.
        changed: ``True`` if the code isn't exactly that commit.
        edits: Short text that's different for different uncommitted changes, so that two
            builds of one commit can be told apart. Empty if it isn't known.
    """

    branch: str
    commit: str
    changed: bool
    edits: str = ""

    @property
    def text(self) -> str:
        """All of it in a few words, such as ``main @ 4a40603 (uncommitted code 3f2a1b)``."""
        where = "" if self.branch == "HEAD" else f"{self.branch} @ "
        # raptaboard looks for "(uncommitted code" to show it in orange.
        edited = f" ({f'uncommitted code {self.edits}'.strip()})" if self.changed else ""
        return f"{where}{self.commit[:HASH_LENGTH]}{edited}"


def _short_hash(content: bytes) -> str:
    return hashlib.sha256(content).hexdigest()[:EDITS_LENGTH]


def files_hash(folder: Path) -> str:
    """A short hash of the code in a folder: the same for the same files, whenever they were copied there.

    Args:
        folder: Where ``robot.py`` is.

    Returns:
        The hash, or an empty string if there's no code in it.
    """
    found = []
    for file in sorted(folder.rglob("*")):
        # deploy.json has the time of the deploy, so it's always different.
        if file.suffix in CODE_FILES and file != folder / "deploy.json" and file.is_file():
            found.append(f"{file.relative_to(folder).as_posix()} {hashlib.sha256(file.read_bytes()).hexdigest()}")
    return _short_hash("\n".join(found).encode()) if found else ""


def from_deploy(data: dict[str, str], folder: Path | None = None) -> CodeVersion | None:
    """Read what ``robotpy deploy`` saved.

    Args:
        data: ``deployinfo.get_deploy_data()`` on the robot.
        folder: Where the code is, to tell uncommitted changes apart.

    Returns:
        The version, or ``None`` if the code wasn't deployed from a git repository.

    Example:
        >>> from_deploy({"git-hash": "4a4060312", "git-desc": "4a40603-dirty", "git-branch": "main"}).text
        'main @ 4a40603 (uncommitted code)'
    """
    if not data.get("git-hash"):
        return None
    changed = data.get("git-desc", "").endswith("-dirty")
    edits = files_hash(folder) if changed and folder is not None else ""
    return CodeVersion(data.get("git-branch", "?"), data["git-hash"], changed, edits)


def from_git(folder: Path) -> CodeVersion | None:
    """Ask git about a folder, for the simulator.

    Args:
        folder: A folder in the repository.

    Returns:
        The version, or ``None`` without git or a repository.
    """

    def git(*args: str) -> str:
        done = subprocess.run(["git", *args], cwd=folder, capture_output=True, timeout=5, check=True)
        return done.stdout.decode(errors="replace").strip()

    try:
        # Only files git knows count as changes, as they do for deploy.
        changed = bool(git("status", "--porcelain", "--untracked-files=no"))
        edits = _short_hash(git("diff", "HEAD", "--binary", "--no-color", "--no-ext-diff").encode()) if changed else ""
        return CodeVersion(git("rev-parse", "--abbrev-ref", "HEAD"), git("rev-parse", "HEAD"), changed, edits)
    except (OSError, subprocess.SubprocessError):
        return None


@functools.cache
def code_version() -> CodeVersion | None:
    """The version of the code that's running, or ``None`` if it isn't known."""
    # Here, not at the top: the rest of the library can be read without WPILib.
    from wpilib import deployinfo

    data = deployinfo.get_deploy_data()  # None in the simulator
    if data is None:
        return from_git(Path.cwd())
    # On the robot this library is in a folder beside robot.py.
    return from_deploy(data, Path(__file__).resolve().parents[1])
