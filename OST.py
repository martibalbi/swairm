# built-in
import hashlib
import math
# third-party
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.colors as mcolors
import matplotlib.patches as mpatches
import networkx as nx
# local
import Defines as defines
from Utils import pastel_colors

def aus_hash(peer_id):
    return int(hashlib.md5(str(peer_id).encode()).hexdigest(), 16)

def get_channel_offset_pp(asn, receiver_id, num_channels, slotframe_length):
    """
    OST Eq.4: offsetchannel_PP = h(ASFN + receiver_id) % (NListc - 2)
    """
    if num_channels <= 2:
        return 0
    ASFN = asn // slotframe_length
    key = str(ASFN) + str(receiver_id)
    h = int(hashlib.md5(key.encode()).hexdigest(), 16)
    return (h % (num_channels - 2)) + 2  # Avoid channel 0 and 1 as per OST paper

def get_parent_resource(N, offset):
    """
    Get the parent resource for a given (N, offset) in the resource tree.
    """
    if N == 0:
        return None
    N_parent = N - 1
    offset_parent = offset % (2 ** N_parent)
    return (N_parent, offset_parent)

def is_offset_taken(resource_tree, N, t):
    """
    Check if slot (N, t) or any ancestor/descendant conflicts exist in the resource tree.
    """
    # Check if current node is taken
    if (N, t) in resource_tree:
        return True
    n = N
    tt = t
    # Check ancestors
    while n > 0:
        (n_parent, t_parent) = get_parent_resource(n, tt)
        if (n_parent, t_parent) in resource_tree:
            return True
        else:
            n = n_parent
            tt = t_parent
    # Check descendants
    for (n, x) in resource_tree.keys():
        while n > N:
            # Get direct parent
            n, x = get_parent_resource(n, x)
            if (n, x) == (N, t):
                return True
    return False

def visualize_ost_schedule(robots, gateway, num_robots, num_slots=50, start_slot=0):
    """
    Visualizes the OST schedule: timeslots (x axis), robots+gateway (y axis),
    each cell shows TX/RX activity, colored by channel offset.
    """
    # +1 for gateway
    total_rows = num_robots + 1
    slot_data = np.full((total_rows, num_slots), '', dtype=object)
    channel_data = np.full((total_rows, num_slots), -1, dtype=int)
    
    # Map robot_id to row, gateway gets last row
    robot_id_to_row = {robot.node_id: idx for idx, robot in enumerate(robots[:num_robots])}
    gateway_row = num_robots
    # Gather all TX/RX events
    for slot_offset in range(num_slots):
        abs_slot = start_slot + slot_offset
        for idx in range(num_robots):
            robot = robots[idx]
            pts = robot.pts_params
            if pts['offset'] is not None and pts['N'] is not None:
                sf_len = 2 ** pts['N']
                if (abs_slot % sf_len) == pts['offset']:
                    parent_id = robot.parent_id
                    row = robot_id_to_row[robot.node_id]
                    c = pts['channel'] if pts['channel'] is not None else 0
                    slot_data[row, slot_offset] = f"TX>{parent_id}"
                    channel_data[row, slot_offset] = c
                    # For parent, show RX activity
                    if parent_id == 0:
                        # Put RX in gateway row
                        slot_data[gateway_row, slot_offset] = f"RX<{robot.node_id}"
                        channel_data[gateway_row, slot_offset] = c
                    else:
                        parent = next((r for r in robots if r.node_id == parent_id), None)
                        if parent:
                            parent_row = robot_id_to_row.get(parent_id, None)
                            if parent_row is not None:
                                slot_data[parent_row, slot_offset] = f"RX<{robot.node_id}"
                                channel_data[parent_row, slot_offset] = c
    # Visualization
    num_channels = defines.NUM_CHANNELS
    channel_cmap = pastel_colors
    empty_cell_color = '#f0f0f0'
    cell_colors = np.array([
        [mcolors.to_rgba(channel_cmap[c]) if c >= 0 else mcolors.to_rgba(empty_cell_color) for c in row]
        for row in channel_data
    ])
    fig, ax = plt.subplots(figsize=(14, 4))
    im = ax.imshow(cell_colors, aspect='auto', interpolation='none')
    # Label cells with text
    for i in range(total_rows):
        for j in range(num_slots):
            text = slot_data[i, j]
            if text:
                ax.text(j, i, text, ha='center', va='center', fontsize=4, color='black')
    yticks = [f"Robot {robot.node_id}" for robot in robots[:num_robots]] + ["Gateway"]
    ax.set_yticks(np.arange(total_rows))
    ax.set_yticklabels(yticks, fontsize=8)
    ax.set_xticks(np.arange(0, num_slots, max(1, num_slots // 10)))
    ax.set_xticklabels([str(start_slot + idx) for idx in ax.get_xticks()])
    ax.set_xlabel('Timeslot')
    ax.set_title("OST PTS/PRS Network Schedule Visualization)")
    legend_handles = [
        mpatches.Patch(color=mcolors.to_rgba(channel_cmap[i]), label=f'Ch {i}')
        for i in range(int(num_channels))
    ]
    ax.legend(handles=legend_handles, title='Channel Offsets', title_fontsize=8, fontsize=7, loc='upper left', bbox_to_anchor=(1, 1))
    plt.tight_layout()
    plt.show()

def centered_hierarchy_pos(G, root, width=1.0, vert_gap=0.7, vert_loc=0, xcenter=0.5, pos=None):
    """
    Recursive tree layout: centers children under parent, even for custom child logic.
    Returns dict: node -> (x, y)
    """
    if pos is None:
        pos = {root: (xcenter, vert_loc)}
    else:
        pos[root] = (xcenter, vert_loc)
    children = [child for child in G.successors(root)]
    if len(children) == 0:
        return pos
    # Compute width for each child and recurse
    dx = width / len(children)
    nextx = xcenter - width/2 + dx/2
    for child in children:
        pos = centered_hierarchy_pos(G, child, width=dx, vert_gap=vert_gap,
                                    vert_loc=vert_loc-vert_gap, xcenter=nextx, pos=pos)
        nextx += dx
    return pos

def visualize_resource_tree(resource_tree, node_id, max_N=8, taken_color='dodgerblue', free_color='lightgray', owner_colors=None):
    G = nx.DiGraph()
    for N in range(max_N):
        for t in range(2 ** N):
            G.add_node((N, t))
            left = (N + 1, t)
            right = (N + 1, t + 2 ** N)
            G.add_node(left)
            G.add_node(right)
            G.add_edge((N, t), left)
            G.add_edge((N, t), right)
    for t in range(2 ** max_N):
        G.add_node((max_N, t))

    # Determine node color (taken/free)
    node_colors = []
    for node in G.nodes():
        if node in resource_tree:
            if owner_colors and resource_tree[node] in owner_colors:
                node_colors.append(owner_colors[resource_tree[node]])
            else:
                node_colors.append(taken_color)
        else:
            node_colors.append(free_color)

    root = (0, 0)
    pos = centered_hierarchy_pos(G, root, width=2**max_N)
    fig, ax = plt.subplots(figsize=(max(12, 2**(max_N-2)), max_N * 1.5))
    nx.draw_networkx_edges(G, pos, ax=ax)
    nx.draw_networkx_nodes(G, pos, node_color=node_colors, node_size=600, edgecolors='black')
    for node, (x, y) in pos.items():
        ax.text(x, y, f'({node[0]},{node[1]})', ha='center', va='center', fontsize=8, color='black')
    ax.set_title(f"OST Centered Resource Tree for Node ID {node_id}")
    ax.axis('off')
    handles = [
        mpatches.Patch(color=taken_color, label='Taken resource'),
        mpatches.Patch(color=free_color, label='Free resource')
    ]
    ax.legend(handles=handles, loc='upper right')
    plt.tight_layout()
    plt.show()

def initialize_ost_star(robots, gateway, asn=0):
    """
    Initialize OST data structures and initial schedule for star topology:
    - Assign AUS slots for fallback/negotiation
    - Assign initial PTS/PRS for periodic provisioning (N=2 => 4 slots)
    Parameters:
        robots: list of Robot instances
        gateway: Gateway instance
        asn: starting absolute slot number (usually 0)
    """
    aus_offsets = {node_id: aus_hash(node_id) % defines.AUS_SLOTFRAME_LEN for node_id in range(gateway.num_robots + defines.NUM_GATEWAYS)}

    for robot in robots:
        # 1 --- 1) Autonomous Unicast Slotframe (AUS) assignment ---
        # AUS offset/channel for robot (sender) transmitting to gateway (receiver)
        robot.aus_offsets = aus_offsets
        robot.aus_channel = defines.AUS_CHANNEL  # Fixed channel for AUS slots
        # Gateway's fixed AUS for this robot
        gateway.aus_offsets = aus_offsets
        gateway.aus_channel = defines.AUS_CHANNEL  # Fixed channel for AUS slots

        # --- 2. Data structures ---
        # Initialize PTS parameters for robot and gateway
        N = int(math.ceil(math.log2(gateway.num_robots)))
        robot.update_pts_params(N, None, None)

        # --- 3. Initial Periodic Provisioning ---
        slotframe_len = 2 ** N

        assigned_offset = gateway.find_free_offset(N)
        if assigned_offset is None:
            raise ValueError(f"No free offset found for N={N} in gateway's resource tree for robot {robot.node_id}.")
        
        # Calculate channel offset
        channel = get_channel_offset_pp(asn, gateway.node_id, defines.NUM_CHANNELS, slotframe_len)

        # Mark slot as taken in gateway and robot resource trees
        gateway.mark_resource_taken_in_parent(N, assigned_offset, robot.node_id)
        robot.mark_resource_taken_in_child(N, assigned_offset, gateway.node_id)

        # Update periodic parameters
        robot.update_pts_params(N, assigned_offset, channel)
        gateway.update_prs_params('add', robot.node_id, N, assigned_offset, channel)

def ost_scheduler(robots, gateway, asn):
    """
    Goes through all the nodes, measures traffic and updates PTS/PRS parameters
    with periodic provisioning.
    """

    # 1. Periodic Provisioning
    for robot in robots:
        robot.periodic_provisioning(asn)
