"""Print an issue body listing the related projects pinned below a release.

Usage: related-projects.py <version>. Prints nothing when every project is
current. A pin that cannot be read is listed too, so a moved file or a
changed dependency line shows up instead of silently passing.
"""

import pathlib
import re
import sys
import tomllib
import urllib.request


def version(text):
    return tuple(int(n) for n in re.findall(r"\d+", text)[:3])


def read_pin(project):
    url = f"https://raw.githubusercontent.com/{project['repo']}/HEAD/{project['file']}"
    try:
        with urllib.request.urlopen(url, timeout=30) as reply:
            text = reply.read().decode()
    except OSError as err:
        return None, f"cannot read `{project['file']}` ({err})"
    found = re.search(project["pin"], text)
    if not found:
        return None, f"no epics-rs pin found in `{project['file']}`"
    return found.group(1), None


def main():
    release = sys.argv[1].removeprefix("v")
    listing = pathlib.Path(__file__).with_name("related-projects.toml")
    projects = tomllib.loads(listing.read_text())["project"]
    lines = []
    for project in projects:
        link = f"[{project['repo']}](https://github.com/{project['repo']})"
        pin, problem = read_pin(project)
        if problem:
            lines.append(f"- [ ] {link}: {problem}")
        elif version(pin) < version(release):
            lines.append(f"- [ ] {link}: pins {pin} in `{project['file']}`")
    if lines:
        print(f"epics-rs v{release} is published. These related projects still pin an older release:\n")
        print("\n".join(lines))


main()
