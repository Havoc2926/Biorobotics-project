import time
import os


LOG_FILE = "logs.txt"

def writeLog(message):

    """Write a message to the log file with a timestamp using time.localtime()."""
    t = time.localtime()  # Get current time tuple
    timestamp = "%04d-%02d-%02d %02d:%02d:%02d" % (
        t[0], t[1], t[2], t[3], t[4], t[5]
    )
    with open(LOG_FILE, "a") as f:
        f.write("[%s] %s\n" % (timestamp, message))

def clearLog():

    open(LOG_FILE, "w").close()
    writeLog("Log file cleared.")