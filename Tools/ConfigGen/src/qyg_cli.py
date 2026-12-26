"""Run the generator belonging to the current project, not the installation source."""
from pathlib import Path
import subprocess
import sys


def main():
    cwd = Path.cwd()
    for root in (cwd, *cwd.parents):
        script = root / "Tools/ConfigGen/qyg.py"
        if script.is_file() and (root / "Config").is_dir() and (root / "User_File/Application").is_dir():
            return subprocess.call([sys.executable, str(script), *sys.argv[1:]])
        if (root / ".git").exists():
            break

    if sys.argv[1:] in (["-h"], ["--help"]):
        print(
            "usage: qyg {sync,check,status,gen,gen-modules,select,add,remove,list,diff,new,doctor,board}\n"
            "Run inside a project containing Tools/ConfigGen/qyg.py."
        )
        return 0
    sys.exit("qyg: no project found. Run inside a project containing Tools/ConfigGen/qyg.py.")


if __name__ == "__main__":
    sys.exit(main())
