import omni.log 

CHANNEL = "omni.my.ext"
RESET   = "\x1b[0m"
MAGENTA = "\x1b[38;5;201m"
BOLD    = "\x1b[1m"

def warn(msg: str):
    omni.log.warn(f"{BOLD}{MAGENTA}[AUSPEX]{RESET} {msg}{RESET}", channel=CHANNEL)

def info(msg: str):
    omni.log.info(f"{MAGENTA}[AUSPEX]{RESET} {msg}{RESET}", channel=CHANNEL)