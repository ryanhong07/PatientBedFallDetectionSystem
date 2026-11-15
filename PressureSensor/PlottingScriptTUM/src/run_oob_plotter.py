"""Start the OOB live plotter inside a local virtual environment.

Usage: python src/run_oob_plotter.py [--update]

The first start creates the virtual environment in .venv next to src/ and installs the packages;
later starts only check them. --update upgrades pip and all packages to their latest versions
before starting. Recordings and screenshots are saved in recordings/ and plots/ next to src/.
"""
import os
import sys
import subprocess
import tempfile
import urllib.request

SRC_DIR = os.path.dirname(os.path.abspath(__file__))
# The venv, recordings and screenshots live in the folder above src/
ROOT_DIR = os.path.dirname(SRC_DIR)
VENV_DIR = os.path.join(ROOT_DIR, ".venv")
PLOTTER = os.path.join(SRC_DIR, "oob_plotter.py")

GET_PIP_URL = "https://bootstrap.pypa.io/get-pip.py"

REQUIRED_PACKAGES = ["numpy", "PyQt5", "pyqtgraph", "pyserial"]
# Imports used to check whether the venv already has everything installed
REQUIRED_IMPORTS = "import numpy, PyQt5.QtWidgets, pyqtgraph, serial.tools.list_ports"

if sys.platform.startswith("win"):
    VENV_PYTHON = os.path.join(VENV_DIR, "Scripts", "python.exe")
else:
    VENV_PYTHON = os.path.join(VENV_DIR, "bin", "python")


def run_quiet(args):
    return subprocess.run(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0


def bootstrap_pip():
    # Debian/Ubuntu ship Python without ensurepip unless python3-venv is installed,
    # so fall back to downloading get-pip.py into the venv
    if run_quiet([VENV_PYTHON, "-m", "ensurepip", "--upgrade"]):
        return

    print(f"ensurepip is not available, downloading pip from {GET_PIP_URL}...")
    get_pip = os.path.join(tempfile.gettempdir(), "oob_get-pip.py")
    try:
        urllib.request.urlretrieve(GET_PIP_URL, get_pip)
        subprocess.run([VENV_PYTHON, get_pip], check=True)
    except Exception as exc:
        print(f"Could not install pip into the virtual environment: {exc}")
        print("On Debian/Ubuntu install the venv module and try again:")
        print("    sudo apt install python3-venv")
        sys.exit(1)
    finally:
        if os.path.exists(get_pip):
            os.remove(get_pip)


def ensure_venv(update):
    # 1. Create the venv if it doesn't exist; pip is set up separately because
    #    "python -m venv" fails half-way on systems without ensurepip
    if not os.path.exists(VENV_PYTHON):
        print(f"Creating virtual environment in '{VENV_DIR}'...")
        subprocess.run([sys.executable, "-m", "venv", "--without-pip", VENV_DIR], check=True)

    # 2. Repairs venvs left without pip, e.g. by an earlier failed creation
    if not run_quiet([VENV_PYTHON, "-m", "pip", "--version"]):
        print("Installing pip into the virtual environment...")
        bootstrap_pip()

    # 3. Install the packages only when an import fails (or on --update), so normal starts stay fast
    if update or not run_quiet([VENV_PYTHON, "-c", REQUIRED_IMPORTS]):
        print("Updating packages..." if update else "Installing packages...")
        subprocess.run([VENV_PYTHON, "-m", "pip", "install", "--upgrade", "pip"], check=True)
        subprocess.run([VENV_PYTHON, "-m", "pip", "install", "--upgrade"] + REQUIRED_PACKAGES, check=True)


def main():
    args = sys.argv[1:]
    unknown = [a for a in args if a != "--update"]
    if unknown:
        print(f"Unknown argument(s): {' '.join(unknown)}")
        print(__doc__)
        sys.exit(1)

    if sys.version_info < (3, 9):
        print(f"Python 3.9 or newer is required, this is {sys.version.split()[0]}.")
        sys.exit(1)

    ensure_venv(update="--update" in args)

    # 4. Launch the plotter with the venv's python; recordings and screenshots land in ROOT_DIR
    print("Starting the OOB plotter...")
    result = subprocess.run([VENV_PYTHON, PLOTTER], cwd=ROOT_DIR)
    sys.exit(result.returncode)


if __name__ == "__main__":
    main()
