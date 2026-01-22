# Drop-in replacement logger (paste as-is)
import os
import sys
import traceback
import omni.log

CHANNEL = "omni.my.ext"

# ANSI styling (you already use these)
RESET   = "\x1b[0m"
BOLD    = "\x1b[1m"

MAGENTA = "\x1b[38;5;201m"   # your original
BOR     = "\x1b[38;5;208m"   # "bor" = brown/orange-ish (tweak if you want)

# Optional extras
RED     = "\x1b[38;5;196m"
CYAN    = "\x1b[38;5;45m"


def _caller_loc(skip: int = 2) -> str:
    """
    Returns 'file.py:line' of the caller.
    skip=2 means: caller of info/warn/etc (i.e., the real callsite).
    """
    try:
        f = sys._getframe(skip)
        return f"{os.path.basename(f.f_code.co_filename)}:{f.f_lineno}"
    except Exception:
        return "?:?"


def warn(msg: str, *, stacklevel: int = 0):
    loc = _caller_loc(2 + stacklevel)
    omni.log.warn(f"{BOLD}{BOR}[AUSPEX]{RESET} {loc} {msg}{RESET}", channel=CHANNEL)


def info(msg: str, *, stacklevel: int = 0):
    loc = _caller_loc(2 + stacklevel)
    omni.log.info(f"{MAGENTA}[AUSPEX]{RESET} {loc} {msg}{RESET}", channel=CHANNEL)


def error(msg: str, *, stacklevel: int = 0):
    loc = _caller_loc(2 + stacklevel)
    omni.log.error(f"{BOLD}{RED}[AUSPEX]{RESET} {loc} {msg}{RESET}", channel=CHANNEL)


def exception(msg: str = "Exception", *, stacklevel: int = 0):
    """
    Use inside an `except:` block to include the full traceback (shows the exact throwing line).
    """
    loc = _caller_loc(2 + stacklevel)
    tb = traceback.format_exc()
    omni.log.error(f"{BOLD}{RED}[AUSPEX]{RESET} {loc} {msg}\n{tb}{RESET}", channel=CHANNEL)


# If you want the old names only, you can ignore error/exception.
# Example:
#   try:
#       boom()
#   except Exception:
#       exception("boom() died")
