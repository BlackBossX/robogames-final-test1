import sys

def modify_flight_file():
    filepath = "/home/malan/Desktop/final/Task_Final/flight.py"
    with open(filepath, "r") as r:
        lines = r.readlines()

    out = []
    in_roi_block = False
    
    # We will just rewrite the `line_follow` section to use full frame and hover pattern.
    
    with open(filepath, "w") as w:
        w.write("".join(lines))

modify_flight_file()
