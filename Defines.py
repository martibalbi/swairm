# built-in
import math
# third-party
# local

# Schedule stuff
SLOTFRAME_LENGTH = 101
NUM_CHANNELS = 5

# Simulation stuff
NUM_ROBOTS = 20
MAX_NUM_ROBOTS = 50
NUM_GATEWAYS = 1
NUM_SLOTFRAMES = 500
NUM_ASNS = NUM_SLOTFRAMES * SLOTFRAME_LENGTH
QUEUE_BUFFER = 3
MAX_QUEUE_LENGTH = 20  # Maximum length of a queue for each robot

# GENIAL stuff
MOVING_INTERVAL = SLOTFRAME_LENGTH*3
SCHEDULER_INTERVAL = SLOTFRAME_LENGTH*3  # Run scheduler every 3 slotframes
MAX_LINKS_PER_ROBOT = 15
PARENT_QUEUE_LIMIT = MAX_QUEUE_LENGTH - QUEUE_BUFFER

# OST scheduler stuff
AUS_SLOTFRAME_LEN = 101
AUS_CHANNEL = 1  # Reserved channel for AUS slots
INIT_N = int(math.ceil(math.log2(MAX_NUM_ROBOTS)))  # Initial N for PTS/PRS
DEFAULT_N = 2  # Default N for PTS/PRS
MAX_N = 8
PROVISIONING_INTERVAL_T = SCHEDULER_INTERVAL
EB_SCHEDULE_LENGTH = 397
RPL_SCHEDULE_LENGTH = 41
OST_K = 8 # For ODP

# Wireless stuff
PDR_THRESHOLD = 0.90

# RPL stuff 
I_MIN = 500      # Minimum DIO interval (ASNs)
I_MAX_EXP = 1    # Imax = 1600 ASNs
I_MAX = I_MIN * (2 ** I_MAX_EXP)
RPL_K = 1        # Redundancy constant for DIO
