import datetime
import os


LOG_FILE = "logs.txt"

def writeLog(message):

    timestamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    with open(LOG_FILE, "a", encoding="utf-8") as f:
        f.write(f"[{timestamp}] {message}\n")

def clearLog():

    open(LOG_FILE, "w").close()