# built-in
import math
# third-party
# local

def distance(pos1,pos2):
    (x1,y1) = pos1
    (x2,y2) = pos2
    return math.sqrt( (x1-x2)**2 + (y1-y2)**2 )

# Pastel color palette (Spring Pastels, see [7])
pastel_blue = "#a3c1da"
pastel_green = "#b7e4c7"
pastel_pink = "#ffd6e0"
pastel_lavender = "#cdb4db"
pastel_yellow = "#fff3b0"
pastel_orange = "#ffe5b4"
pastel_red = "#ffb3b3"
pastel_brown = "#d8c4b3"
pastel_colors = [
    pastel_blue, pastel_green, pastel_pink, pastel_lavender,
    pastel_yellow, pastel_orange, pastel_red, pastel_brown
]