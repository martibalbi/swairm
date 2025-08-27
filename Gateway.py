# built-in
import random
import logging
# third-party
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch
# local
from Utils import pastel_colors
from Node import Node
import Defines as defines

class Gateway(Node):
    CHANNEL_INCREMENT = 9
    SLOT_INCREMENT = 5

    def __init__(self, node_id, x, y, slotframe_length, num_channels, robots=None, rank=0, parent_id=None):
        super().__init__(node_id, x, y, rank, parent_id)
        # Initialize Gateway-specific attributes
        self.slotframe_length = slotframe_length 
        self.num_channels = num_channels
        self.robots = robots if robots is not None else []
        self.num_robots = len(self.robots)
        self.schedule = np.zeros((self.slotframe_length, self.num_channels), dtype=int)
        self.pair_list = []
        
        # Initialize statistics
        self.packets_received = {robot.node_id: 0 for robot in self.robots}
        self.latencies = {robot.node_id: [] for robot in self.robots}

    #======================== public ==========================================
    # Initialization methods
    def init_minimal_schedule(self):
        """
        Initializes a minimal schedule: Each robot gets one dedicated slot/channel pair per slotframe.
        The assignment is round-robin over slots and channels.
        """
        slot = 0
        channel = 0
        self._build_pair_list()  # Build the pair list for all (sender, receiver) pairs

        # Reset the schedule
        self.schedule.fill(0)

        for robot in self.robots:
            # Assign a slot/channel pair to each robot
            # Get the index of the (robot.node_id, gateway.node_id) pair
            pair_index = self.pair_to_index(robot.node_id, self.node_id)

            # Find an available slot/channel pair
            cell = self._find_available_cell(robot.node_id, self.node_id)
            if cell:
                slot, channel = cell
                self.schedule[slot, channel] = pair_index
                robot.num_links += 1
                # Success!
            else:
                logging.warning(f"No valid cell found for robot {robot.node_id} to gateway")
    
    # Helper methods
    def plot_network(self, field_length, field_width, scheduler='genial', ax=None, asn=None):
        robot_x = [robot.x for robot in self.robots]
        robot_y = [robot.y for robot in self.robots]
        robot_labels = [f"{robot.node_id}" for robot in self.robots]
        gw_x, gw_y = self.x, self.y

        if ax is None:
            plt.ion()
            fig, ax = plt.subplots(figsize=(10, 6))
        else:
            ax.cla()  # Clear the previous plot

        ax.scatter(robot_x, robot_y, marker='o', color=pastel_colors[0], s=300, label='Robots')
        ax.scatter([gw_x], [gw_y], marker='^', color=pastel_colors[1], s=200, label='Gateway')

        for i, label in enumerate(robot_labels):
            ax.text(robot_x[i]+2, robot_y[i], label, fontsize=12, color='black')
        ax.text(gw_x, gw_y+1.2, f"Gateway", fontsize=14, color='black', fontweight='bold')

        if asn is not None:
            ax.text(
                0.02, 0.97, f"ASN: {asn}", 
                transform=ax.transAxes, 
                fontsize=14, color='black', 
                verticalalignment='top', 
                bbox=dict(boxstyle="round,pad=0.3", fc=pastel_colors[2], ec="gray", alpha=0.7)
            )

        for robot in self.robots:
            if scheduler == 'ost':
                ax.text(robot.x, robot.y + 2, f"R:{robot.rank:.1f}", fontsize=8, color='gray')
            if robot.parent_id is not None:
                parent = next((n for n in self.robots + [self] if n.node_id == robot.parent_id), None)
                if parent:
                    arrow = FancyArrowPatch(
                        (robot.x, robot.y), (parent.x, parent.y),
                        arrowstyle='-|>', mutation_scale=10,
                        color='gray', linewidth=0.75
                    )
                    ax.add_patch(arrow)

        ax.set_title("Robot Testbed", fontsize=16)
        ax.set_xlabel("X (m)", fontsize=12)
        ax.set_ylabel("Y (m)", fontsize=12)
        ax.set_xlim(-5, field_length + 5)
        ax.set_ylim(-5, field_width + 10)
        ax.grid(False)
        plt.draw()
        plt.pause(0.01)
        return ax
    
    def pair_to_index(self, sender_id, receiver_id):
        """
        Returns the index of the (sender_id, receiver_id) pair.
        """
        return self.pair_list.index((sender_id, receiver_id))

    def index_to_pair(self, index):
        """
        Returns the (sender_id, receiver_id) pair for a given index.
        """
        return self.pair_list[index]
    
    def print_schedule(self):
        """
        Prints the schedule as a matrix, with each cell showing 'sender_id -> receiver_id'
        if assigned, or empty if not.
        """
        print("Schedule Matrix (Slot x Channel):")
        header = "      " + "  ".join([f"Ch{ch:2d}" for ch in range(self.num_channels)])
        print(header)
        print("-" * len(header))
        for slot in range(self.slotframe_length):
            row = [f"{slot:3d} |"]
            for channel in range(self.num_channels):
                pair_index = self.schedule[slot, channel]
                if pair_index != 0:
                    sender, receiver = self.index_to_pair(pair_index)
                    cell = f"{sender}->{receiver}"
                else:
                    cell = "     "
                row.append(f"{cell:7}")
            print(" ".join(row))
    
    # GENIAL methods
    def replace_link(self, sender, old_receiver_id, new_receiver_id):
        """
        Removes the link from sender to old_receiver and adds a new link to new_receiver.
        """

        num_old_links = sender.num_links
        old_link_index = self.pair_to_index(sender.node_id, old_receiver_id)
        new_link_index = self.pair_to_index(sender.node_id, new_receiver_id)

        # Find the old link's slot and channel
        for _ in range(num_old_links):
            slot_found = False
            for slot in range(self.slotframe_length):
                for channel in range(self.num_channels):
                    if self.schedule[slot, channel] == old_link_index:
                        self.schedule[slot, channel] = 0  # Remove the old link
                        sender.num_links -= 1
                        slot_found = True
                        old_slot = slot
                        old_channel = channel
                        break
                if slot_found:
                    break
            if not slot_found:
                raise ValueError(f"Old link index {old_link_index} not found in schedule.")
        
        if sender.num_links != 0:
            raise ValueError(f"Invalid state: sender.num_links should be 0, but is {sender.num_links}.")
            
        # Attempt to add at least as many links as before
        found = False
        for _ in range(num_old_links):
            logging.debug(f"Trying to add new link from {sender.node_id} to {new_receiver_id}.")
            cell = self._find_available_cell(sender.node_id, new_receiver_id)
            if cell:
                slot, channel = cell
                self.schedule[slot, channel] = new_link_index
                sender.num_links += 1
                found = True
        
        if not found:
            logging.warning(f"No available slot/channel found for new link from {sender.node_id} to {new_receiver_id}.")
            return False, old_slot, old_channel
        
        return True, None, None

    def apply_action(self, robot, parent, action):
        """
        Applies 'add', 'hold', or 'remove' action for the robot's link to its parent.
        Ensures no slot conflict: a robot cannot send or receive more than once in the same slot,
        regardless of channel.
        """
        pair_index = self.pair_to_index(robot.node_id, parent.node_id)

        # Find all (slot, channel) pairs currently assigned to this link
        assigned = [
            (slot, channel)
            for slot in range(self.slotframe_length)
            for channel in range(self.num_channels)
            if self.schedule[slot, channel] == pair_index
        ]

        assert len(assigned) == robot.num_links, \
            f"Robot {robot.node_id} has {robot.num_links} links, but found {len(assigned)} assigned slots."
        
        if action == "add":
            # Add a new link in a free slot/channel without slot conflict
            cell = self._find_available_cell(robot.node_id, parent.node_id)
            if cell:
                slot, channel = cell
                self.schedule[slot, channel] = pair_index
                robot.num_links += 1
                return True # Added successfully
            return False # No free slot/channel found for adding a link

        elif action == "remove":
            # Remove one assigned link if more than one exists
            if assigned:
                slot, channel = assigned[random.randint(0, len(assigned) - 1)]
                self.schedule[slot, channel] = 0
                robot.num_links -= 1
                return True
            return False # No links to remove
        
        elif action == "hold":
            # Do nothing, just hold the existing links
            return True
        
        else:
            raise ValueError(f"Unknown action: {action}. Must be 'add', 'hold', or 'remove'.")

    #======================== private ==========================================
    # Helper methods
    def _build_pair_list(self):
        """
        Build and store the list of all possible (sender, receiver) pairs.
        """
        self.pair_list = [(None, None)]
        all_nodes = [self] + self.robots
        for sender in all_nodes:
            for receiver in all_nodes:
                if sender.node_id != receiver.node_id:
                    self.pair_list.append((sender.node_id, receiver.node_id))

    # GENIAL methods
    def _is_slot_conflict(self, robot_id, parent_id, slot):
            """
            Returns True if robot or parent is already scheduled in this slot (any channel)
            """

            for ch in range(self.num_channels):
                idx = self.schedule[slot, ch]
                if idx == 0:
                    continue
                sender_id, receiver_id = self.index_to_pair(idx)
                if robot_id in (sender_id, receiver_id) or parent_id in (sender_id, receiver_id):
                    return True
            return False
    
    def _find_available_cell(self, robot_id, parent_id):
        """
        Finds a slot/channel cell for a new link that is as spread out as possible.
        Returns (slot, channel) or None if no valid cell is found.
        """
        start_slot = random.randint(0, self.slotframe_length - 1)
        start_channel = random.randint(0, self.num_channels - 1)

        for slot_offset in range(self.slotframe_length*self.CHANNEL_INCREMENT):
            slot = (start_slot + self.SLOT_INCREMENT * slot_offset) % self.slotframe_length
            # Check for slot conflict
            if self._is_slot_conflict(robot_id, parent_id, slot):
                continue
            for channel_offset in range(self.num_channels):
                channel = (start_channel + self.CHANNEL_INCREMENT * channel_offset) % self.num_channels
                if self.schedule[slot, channel] == 0:
                    # Free cell found
                    return (slot, channel)

        # No free cell found
        return None

    # Other methods
    def __repr__(self):
        return f"Gateway: pos=({self.x:.1f},{self.y:.1f}), schedule={self.schedule}"
    