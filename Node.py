# built-in
import random
import logging
import math
# third-party
import matplotlib.pyplot as plt
# local
import Defines as defines
from OST import is_offset_taken, get_channel_offset_pp

class Node:
    def __init__(self, node_id, x, y, rank, parent_id):
        # Basic attributes for the node
        self.node_id = node_id              # Unique identifier for the node
        self.x = x                          # X-coordinate of the node's position
        self.y = y                          # Y-coordinate of the node's position
        self.queue = []                     # Queue for messages to be sent
        self.num_links = 0                  # Number of links in the schedule
        self.children = []                  # List of child nodes
        self.num_children = 0               # Number of children
        self.num_hops = 0                   # Number of hops to the gateway
        self.num_packets_lost_wireless = 0  # Number of packets lost due to wireless issues
        self.num_packets_lost_queue = 0     # Number of packets lost due to full queue
        self.num_packets_lost_latency = 0   # Number of packets lost due to max latency

        # RPL-related attributes
        self.rank = rank                                   # Rank in the network for RPL
        self.parent_id = parent_id                         # ID of the parent
        self.dio_interval = defines.I_MIN                  # Current Trickle interval (in ASNs), start with I_MIN
        self.dio_timer = random.randint(defines.I_MIN//2, 
                                        defines.I_MIN)     # ASN ticks until next DIO
        self.dio_counter = 0                               # Number of consistent DIOs heard this interval
        self.rpl_queue = []                                # Queue for RPL messages to be sent

        # OST stuff
        self.aus_offsets = {}                              # AUS offsets for each robot
        self.aus_channel = defines.AUS_CHANNEL             # Channel for AUS slot
        self.aus_slotframe_len = defines.AUS_SLOTFRAME_LEN # AUS length fixed per OST paper
        self.pts_params      = {'N': defines.MAX_N,
                                'offset': None,
                                'channel': None}           # With parent {'N': 2, 'offset': None, 'channel': None}
        self.prs_params      = {}                          # With children {child_id: {'N': 2, 'offset': None, 'channel': None}}
        self.resource_tree   = {}                          # For PRS: {(N, t): taken_by=(child_id, parent_id)}
        self.traffic_stats   = {'count': 0,
                                'interval_start': 0}       # {'count': 0, 'interval_start': 0}
    
    #======================== public ==========================================
    # Initialization methods
    def indicate_elements(self, wireless, node_lookup):
        self.wireless = wireless       # Store reference to wireless module for PDR calculations
        self.node_lookup = node_lookup # Store lookup for node IDs to Robot objects

    # Helper methods
    def get_queue_size(self):
        return len(self.queue)
    
    def update_pts_params(self, N, offset, channel):
        """
        Update PTS parameters.
        """
        self.pts_params['N'] = N
        self.pts_params['offset'] = offset
        self.pts_params['channel'] = channel

    def update_prs_params(self, action, child_id, N=None, offset=None, channel=None):
        """
        Update PRS parameters for a child node.
        """
        if action == 'add':
            self.prs_params[child_id] = {'N': N, 'offset': offset, 'channel': channel}
        elif action == 'remove':
            if child_id in self.prs_params:
                del self.prs_params[child_id]
            else:
                logging.warning(f"Attempted to remove non-existent child {child_id} from PRS parameters.")

    def mark_resource_taken_in_child(self, N, offset, parent_id):
        """
        Mark a resource as taken in the child's resource tree.
        """
        if (N, offset) in self.resource_tree:
            logging.warning(f"Resource {(N, offset)} already taken by {self.resource_tree[(N, offset)]}. Overwriting with {(self.node_id, parent_id)}.")
        self.resource_tree[(N, offset)] = (self.node_id, parent_id)
        logging.debug(f"Resource {(N, offset)} marked as taken in child {self.node_id} with parent {parent_id}.")

    def mark_resource_taken_in_parent(self, N, offset, child_id):
        """
        Mark a resource as taken in the parent's resource tree.
        """
        if (N, offset) in self.resource_tree:
            logging.warning(f"Resource {(N, offset)} already taken by {self.resource_tree[(N, offset)]}. Overwriting with {(child_id, self.node_id)}.")
        self.resource_tree[(N, offset)] = (child_id, self.node_id)
        logging.debug(f"Resource {(N, offset)} marked as taken in parent {self.node_id} for child {child_id}.")

    def remove_resource_in_child(self, N, offset, parent_id):
        """
        Remove a resource from the resource tree.
        """
        if (N, offset) in self.resource_tree and self.resource_tree[(N, offset)] == (self.node_id, parent_id):
            del self.resource_tree[(N, offset)]
            logging.debug(f"Resource {(N, offset)} removed from resource tree of Node {self.node_id}.")
        else:
            logging.warning(f"Attempted to remove non-existent resource {(N, offset)} taken by {(self.node_id, parent_id)} from resource tree.")
    
    def remove_resource_in_parent(self, N, offset, child_id):
        """
        Remove a resource from the parent's resource tree.
        """
        if (N, offset) in self.resource_tree and self.resource_tree[(N, offset)] == (child_id, self.node_id):
            del self.resource_tree[(N, offset)]
            logging.debug(f"Resource {(N, offset)} removed from parent {self.node_id} for child {child_id}.")
        else:
            logging.warning(f"Attempted to remove non-existent resource {(N, offset)} taken by {(child_id, self.node_id)} from parent's resource tree.")

    # Wireless communication methods
    def receive_packet(self, packet, current_asn):
        """
        Simulates receiving a packet. Keeps track of stats.
        """
        packet_type = packet.get('type', None)
        sender_id = packet.get('sender_id', None)
        latency = current_asn - packet.get('asn', current_asn)

        if self.node_id == 0:
            self.packets_received[sender_id] += 1
            self.latencies[sender_id].append(latency)
        else:
            if packet_type == 'data':
                self.queue.append(packet)
                self.traffic_stats['count'] += 1
            elif packet['type'] == 'DIO':
                # Process RPL DIO packet
                self._process_rpl_dio(packet, current_asn)

    # RPL/OST methods
    def update_rank(self, parent):
        # rank needs to be updated based on the current connectivity state
        pdr = self.wireless.get_pdr(self.node_id, parent.node_id)
        self.rank = parent.rank + 1.0 / pdr if pdr > 0 else float('inf')
    
    def trickle_increment(self, asn):
        # Called every time step
        self.dio_timer -= 1
        if self.dio_timer <= 0:
            # Time to send a DIO
            self.dio_timer = random.randint(self.dio_interval // 2, self.dio_interval)
            # Only send DIO if not suppressed (k redundancy)
            if self.dio_counter < defines.RPL_K:
                # Add RPL DIO packet to queue
                dio_packet = {
                    'type': 'DIO',
                    'sender_id': self.node_id,
                    'asn': asn,
                    'rank': self.rank,
                    'parent_id': self.parent_id
                }
                # self.rpl_queue.append(dio_packet)
                return True  # Will transmit DIO
            # Not transmitting due to redundancy, but reset interval
            self.dio_counter = 0
            if self.dio_interval < defines.I_MAX:
                self.dio_interval = min(self.dio_interval * 2, defines.I_MAX)
        return False
    
    def on_parent_update(self, old_parent_id, new_parent_id, asn):
        """
        Handles updates when a robot changes its parent.
        """
        old_N = self.pts_params['N']
        old_offset = self.pts_params['offset']
        old_parent = self.node_lookup[old_parent_id]

        # Allocate in parent's resource tree
        new_parent = self.node_lookup[new_parent_id]

        # Remove old resource from my tree
        self.remove_resource_in_child(old_N, old_offset, old_parent_id)

        logging.debug(f"ASN {asn}: Robot {self.node_id} attempting resource allocation with new parent {new_parent_id}. Old parent was {old_parent_id} with N={old_N}, offset={old_offset}.")
        # get potential channel and offset from parent
        return_val = self._allocate(new_parent, self.pts_params['N'], asn, max_retries=256)
        
        if return_val['result'] == 'success':
            # Remove myself from old parent's resource tree and PRS parameters
            old_parent.remove_resource_in_parent(old_N, old_offset, self.node_id)
            old_parent.update_prs_params('remove', self.node_id)

            # Update my PTS parameters
            self.update_pts_params(return_val['N'], return_val['offset'], return_val['channel'])
            logging.info(f"ASN {asn}: Robot {self.node_id} updated PTS parameters with parent {new_parent_id}: N={self.pts_params['N']}, offset={self.pts_params['offset']}, channel={self.pts_params['channel']}")
            
            # Double update my parent parameters
            new_parent.update_prs_params('add', self.node_id, self.pts_params['N'], self.pts_params['offset'], self.pts_params['channel'])

            # Mark resource as taken in my tree
            self.mark_resource_taken_in_child(self.pts_params['N'], self.pts_params['offset'], new_parent_id)

            # Reset stats
            self.traffic_stats = {'count': 0, 'interval_start': 0}
            # TODO: simulate negotiation

        else:
            # Keep old parent
            self.parent_id = old_parent_id
            self.mark_resource_taken_in_child(old_N, old_offset, old_parent_id)
            logging.error(f"ASN {asn}: Robot {self.node_id} failed to allocate resources with parent {new_parent_id}.")

    def attempt_resource_allocation(self, child_id, N, current_asn, starting_offset=0):
        """
        Try to allocate a collision-free periodic slot (N, offset) for the child node.
        
        Parameters:
            child_id (int): The child robot's node ID requesting allocation.
            N (int): The exponent indicating slotframe size (2^N slots).
            current_asn (int): The current absolute slot number (ASN).
        Returns:
            dict: {
                'result': 'success' or 'failure',
                'N': N (int),
                'offset': t (int) or None,
                'channel': assigned channel offset (int) or None
            }
        """
        slotframe_len = 2 ** N

        # Remove any existing allocation for this child
        if child_id in self.prs_params:
            old_N = self.prs_params[child_id]['N']
            old_offset = self.prs_params[child_id]['offset']
            self.remove_resource_in_parent(old_N, old_offset, child_id)
        else:
            old_N = None
            old_offset = None
            logging.debug(f"ASN {current_asn}: Child {child_id} has no previous allocation.")
        
        # Search for a free offset in the resource tree
        free_offset = self.find_free_offset(N, starting_offset)

        if free_offset is None:
            # No free offset found
            # keep old resource
            if old_N is not None:
                self.mark_resource_taken_in_parent(old_N, old_offset, child_id)
            return {'result': 'failure', 'N': old_N, 'offset': None, 'channel': None}
        
        # Calculate channel offset
        channel = get_channel_offset_pp(current_asn, self.node_id, defines.NUM_CHANNELS, slotframe_len)

        # Mark resource as taken in the resource tree
        self.mark_resource_taken_in_parent(N, free_offset, child_id)

        # Update PRS parameters for the child
        self.update_prs_params('add', child_id, N, free_offset, channel)

        logging.info(f"ASN {current_asn}: Robot {self.node_id} allocated resources for child {child_id}: N={N}, offset={free_offset}, channel={channel}")

        return {
            'result': 'success',
            'N': N,
            'offset': free_offset,
            'channel': channel
        }
    
    def periodic_provisioning(self, asn):
        """
        Periodic provisioning logic for PTS/PRS.
        This method should be called periodically to update PTS/PRS parameters.
        """
        count = self.traffic_stats['count']
        interval_start = self.traffic_stats['interval_start']

        logging.debug(f"ASN {asn}: Robot {self.node_id} periodic provisioning: count={count}, interval_start={interval_start}")

        # if no data, use largest N
        desired_N = defines.MAX_N if count == 0 else max(1, min(defines.MAX_N, int(math.floor(math.log2((asn - interval_start) / count)))))
        # get current params
        current_N = self.pts_params['N']
        logging.debug(f"ASN {asn}: Robot {self.node_id} periodic provisioning: count={count}, interval_start={interval_start}, desired_N={desired_N}, current_N={current_N}") 
        
        if current_N is None or current_N != desired_N:
            # Remove current resource from my tree
            self.remove_resource_in_child(current_N, self.pts_params['offset'], self.parent_id)

            # Have parent allocate resources
            parent = self.node_lookup[self.parent_id]
            # get channel and offset from parent or False if allocation failed
            return_val = self._allocate(parent, desired_N, asn, max_retries=256)
            
            if return_val['result'] == 'success':
                # Update PTS parameters
                self.update_pts_params(return_val['N'], return_val['offset'], return_val['channel'])
                logging.info(f"ASN {asn}: Robot {self.node_id} updated PTS parameters with parent {self.parent_id}: N={self.pts_params['N']}, offset={self.pts_params['offset']}, channel={self.pts_params['channel']}")
                
                # Mark resource as taken in my tree as well
                self.mark_resource_taken_in_child(self.pts_params['N'], self.pts_params['offset'], self.parent_id)

                # Reset stats
                self.traffic_stats = {'count': 0, 'interval_start': 0}
                # TODO: simulate negotiation

            else:
                logging.error(f"ASN {asn}: Robot {self.node_id} failed to allocate resources with parent {self.parent_id}, resource tree is {parent.resource_tree}, my resource tree {self.resource_tree}.")
                raise RuntimeError(f"ASN {asn}: Robot {self.node_id} failed to allocate resources with parent {self.parent_id}.")

        # reset traffic stats for next interval
        self.traffic_stats['count'] = 0
        self.traffic_stats['interval_start'] = asn

    def on_demand_provisioning(self, asn):
        """
        On-demand provisioning logic for PTS/PRS.
        """
        receiver = self.node_lookup.get(self.parent_id)

        for m in range(1, defines.OST_K + 1):
            # Find the first free m in which the nodes are free
            current_asn = asn + m
            is_busy = False

            # Check if sender is busy
            sender_tx_slotframe_len = 2 ** self.pts_params['N']
            if current_asn % sender_tx_slotframe_len == self.pts_params['offset']:
                # Sender is busy transmitting, skip this m
                continue
            for child in self.children:
                sender_rx_slotframe_len = 2 ** self.prs_params[child.node_id]['N']
                if current_asn % sender_rx_slotframe_len == self.prs_params[child.node_id]['offset']:
                    is_busy = True
                    break # Node is busy receiving, skip this m

            if is_busy:
                continue

            # Check if receiver is busy
            receiver_slotframe_len = 2 ** receiver.pts_params['N']
            if current_asn % receiver_slotframe_len == receiver.pts_params['offset']:
                # Receiver is busy transmitting, skip this m
                continue
            for child in receiver.children:
                receiver_rx_slotframe_len = 2 ** receiver.prs_params[child.node_id]['N']
                if current_asn % receiver_rx_slotframe_len == receiver.prs_params[child.node_id]['offset']:
                    is_busy = True
                    break

            if is_busy:
                continue

            # If we reach here, both sender and receiver are free
            logging.debug(f"ASN {asn}: Robot {self.node_id} found free slot for ODP with m={m}.")
            return m
        
        # If no free m found, return None
        logging.debug(f"ASN {asn}: Robot {self.node_id} could not find a free slot for ODP.")
        return None

    def find_free_offset(self, N, starting_offset=0):
        assigned_offset = None
        slotframe_len = 2 ** N
        # Find first free offset in resource tree
        for offset in range(starting_offset, slotframe_len):
            # Check if offset available in gateway's resource tree
            if not is_offset_taken(self.resource_tree, N, offset):
                assigned_offset = offset
                break
        
        return assigned_offset
    
    #======================== private ==========================================
    # RPL/OST methods
    def _process_rpl_dio(self, dio_packet, current_asn):
        """
        Processes a received RPL DIO packet.
        """
        neighbor_id = dio_packet['sender_id']
        neighbor_rank = dio_packet['rank']
        neighbor_parent = dio_packet['parent_id']

        pdr = self.wireless.get_pdr(self.node_id, neighbor_id)
        if neighbor_id == 0 or neighbor_parent == 0:
            link_etx = 1.0 / pdr
            candidate_rank = neighbor_rank + link_etx
            if candidate_rank < self.rank:
                old_parent_id = self.parent_id
                # Update parent if the new rank is better
                self.parent_id = neighbor_id
                self.rank = candidate_rank
                self.on_parent_update(old_parent_id, neighbor_id, current_asn)
                logging.debug(f"ASN {current_asn}: Robot {self.node_id} started negotiation to change parent from {old_parent_id} to {neighbor_id} with rank {candidate_rank:.2f}")   
            else:
                self.dio_counter += 1

    def _trickle_reset(self):
        self.dio_interval = defines.I_MIN
        self.dio_timer = random.randint(self.dio_interval // 2, self.dio_interval)
        self.dio_counter = 0

    def _allocate(self, parent, N, asn, max_retries=256):
        """
        Try allocating a resource from the parent.
        """
        starting_offset = 0
        retry = 0
        while N <= defines.MAX_N and retry < max_retries:
            retry += 1
            logging.debug(f"ASN {asn}: Robot {self.node_id} attempting resource allocation with parent {parent.node_id} for N={N}, starting_offset={starting_offset}. Retry {retry}/{max_retries}.")
            return_val = parent.attempt_resource_allocation(self.node_id, N, asn, starting_offset)
            if return_val['result'] == 'success':
                # Check for local conflicts
                if is_offset_taken(self.resource_tree, return_val['N'], return_val['offset']):
                    return_val['result'] = 'failure'
                    # Try next offset in this N
                    starting_offset = return_val['offset'] + 1
                    if starting_offset >= 2 ** return_val['N']:
                        # No more offsets available for this N, try next N
                        N = min(N + 1, defines.MAX_N)
                        starting_offset = 0
                else:
                    return return_val
            else:
                # No resource avalable for this N, try next N
                N = min(N + 1, defines.MAX_N)
        return {'result': 'failure', 'N': None, 'offset': None, 'channel': None}
    