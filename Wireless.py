# built-in
import math
import random
import logging
# third-party
import numpy as np
# local
from Utils import distance
import Defines as defines

class Wireless:

    TWO_DOT_FOUR_GHZ         = 2400000000    # Hz
    SPEED_OF_LIGHT           = 299792458     # m/s
    # RSSI and PDR relationship obtained by experiment; dataset was available
    # at the link shown below:
    # http://wsn.eecs.berkeley.edu/connectivity/?dataset=dust
    RSSI_PDR_TABLE     = {
        -97: 0.0000,  # this value is not from experiment
        -96: 0.1494,
        -95: 0.2340,
        -94: 0.4071,
        # <-- 50% PDR is here, at RSSI=-93.6
        -93: 0.6359,
        -92: 0.6866,
        -91: 0.7476,
        -90: 0.8603,
        -89: 0.8702,
        -88: 0.9324,
        -87: 0.9427,
        -86: 0.9562,
        -85: 0.9611,
        -84: 0.9739,
        -83: 0.9745,
        -82: 0.9844,
        -81: 0.9854,
        -80: 0.9903,
        -79: 1.0000,  # this value is not from experiment
    }
    PISTER_HACK_LOWER_SHIFT  = 40 #dB
    TX_POWER                 = 0
    ANTENNA_GAIN             = 0

    def __init__(self, nodes, scheduler='genial'):
        self.nodes = nodes
        self.scheduler = scheduler
        self.connectivity_matrix = np.zeros((len(nodes), len(nodes)))
        self.last_update_coordinates = [(node.x, node.y) for node in nodes]
    
    #======================== public ==========================================
    
    def initialize_connectivity(self):
        for i, node_a in enumerate(self.nodes):
            for j, node_b in enumerate(self.nodes):
                if i < j:  # Only calculate for one half of the matrix
                    dist = distance((node_a.x, node_a.y), (node_b.x, node_b.y))
                    shift_value = random.uniform(0, self.PISTER_HACK_LOWER_SHIFT)
                    rssi_value = self._friisModel(dist) - shift_value
                    pdr = self._rssi_to_pdr(rssi_value)
                    self.connectivity_matrix[i][j] = pdr
                    self.connectivity_matrix[j][i] = pdr  # Make it symmetrical

    def update_connectivity(self):
        """
        Updates the connectivity matrix based on the current positions of the nodes.
        Nodes only update their connectivity if they have moved more than 5 cm since the last update.
        """

        for i, node in enumerate(self.nodes):
            new_coordinates = (node.x, node.y)
            if distance(new_coordinates, self.last_update_coordinates[i]) > 0.1:  # 10 cm
                self.last_update_coordinates[i] = new_coordinates
                # Update connectivity with gateway
                for j, other_node in enumerate(self.nodes):
                    if i < j or j == 0:
                        dist = distance(new_coordinates, (other_node.x, other_node.y))
                        shift_value = random.uniform(0, self.PISTER_HACK_LOWER_SHIFT)
                        rssi_value = self._friisModel(dist) - shift_value
                        pdr = self._rssi_to_pdr(rssi_value)
                        self.connectivity_matrix[i][j] = pdr
                        self.connectivity_matrix[j][i] = pdr  # Make it symmetrical

    def simulate_communication(self, sender, receiver, slot, channel, current_asn):
        """
        Simulates communication between sender and receiver.
        If the PDR is greater than a random value, the communication is successful.
        """
        if sender.node_id == receiver.node_id:
            return
        
        # Get connectivity between sender and receiver
        connectivity = self.connectivity_matrix[sender.node_id][receiver.node_id]

        # Check if node has packets in its queue
        if sender.get_queue_size() > 0:
            packet = sender.queue.pop(0)  # Get the first packet in the queue
            # Simulate packet transmission
            if random.random() < connectivity:
                # Successful transmission
                receiver.receive_packet(packet, current_asn)
            else:
                # Failed transmission
                # Return the packet to the sender's queue only if we receive the (fake) "ack"
                if random.random() < connectivity:
                    sender.queue.insert(0, packet)
                else:
                    # Packet is lost, keep track
                    sender.num_packets_lost_wireless += 1
            if sender.get_queue_size() > 0 and self.scheduler == 'ost':
                # Start ODP
                m = sender.on_demand_provisioning(current_asn)
                if m is not None:
                    # If m is not None, it means we found a free slot
                    # Simulate transmission, not necessary to wait for m ASNs
                    logging.debug(f"Sender {sender.node_id} sending ODP packet to Receiver.")
                    packet = sender.queue.pop(0)  # Get the next packet in the queue
                    if random.random() < connectivity:
                        # Successful ODP transmission
                        receiver.receive_packet(packet, current_asn)
                    else:
                        # Failed ODP transmission
                        # Return the packet to the sender's queue
                        sender.queue.insert(0, packet)
                else:
                    # No free slot found for ODP
                    logging.info(f"Sender {sender.node_id} could not find a free slot for ODP to Receiver {receiver.node_id} in Slot {slot}, Channel {channel}.")
        else:
            # No packets to send
            logging.info(f"Sender {sender.node_id} has no packets to send to Receiver {receiver.node_id} in Slot {slot}, Channel {channel}.")

    def send_rpl_dio(self, slot, channel, current_asn):
        """
        Gathers available RPL DIO packets and sends them.
        TODO: what if multiple nodes have packets?
        """
        for node in self.nodes:
            if current_asn % defines.NUM_ROBOTS == node.node_id:
                dio_packet = {
                    'type': 'DIO',
                    'sender_id': node.node_id,
                    'asn': current_asn,
                    'rank': node.rank,
                    'parent_id': node.parent_id
                }

                # Simulate sending the RPL DIO packet
                for neighbor in self.nodes:
                    if neighbor.node_id != node.node_id and neighbor.node_id != 0:  # Don't send to self or gateway
                        connectivity = self.get_pdr(node.node_id, neighbor.node_id)
                        if random.random() < connectivity:
                            # Simulate communication
                            logging.debug(f"Node {node.node_id} sending RPL DIO to Node {neighbor.node_id} at ASN {current_asn}.")
                            neighbor.receive_packet(dio_packet, current_asn)

            if len(node.rpl_queue) > 0:
                packet = node.rpl_queue.pop(0)
                # Simulate sending the RPL DIO packet
                for neighbor in self.nodes:
                    if neighbor.node_id != node.node_id and neighbor.node_id != 0:  # Don't send to self or gateway
                        connectivity = self.get_pdr(node.node_id, neighbor.node_id)
                        if random.random() < connectivity:
                            # Simulate communication
                            logging.debug(f"Node {node.node_id} sending RPL DIO to Node {neighbor.node_id} at ASN {current_asn}.")
                            neighbor.receive_packet(packet, current_asn)
                        
    def get_pdr(self, sender_id, receiver_id):
        """
        Returns the Packet Delivery Ratio (PDR) between sender and receiver.
        If the sender or receiver is not found, returns 0.0.
        """
        if sender_id < 0 or receiver_id < 0:
            return 0.0
        
        if sender_id >= len(self.nodes) or receiver_id >= len(self.nodes):
            return 0.0
        
        pdr = self.connectivity_matrix[sender_id][receiver_id]
        
        assert pdr >= 0.0
        assert pdr <= 1.0
        
        return pdr

    #======================== private =========================================

    def _friisModel(self, distance):

        # sqrt and inverse of the free space path loss (fspl)
        if distance == 0:
            return float('-inf')  # Return negative infinity for zero distance to indicate no signal
        free_space_path_loss = (
                self.SPEED_OF_LIGHT / (4 * math.pi * distance * self.TWO_DOT_FOUR_GHZ)
        )

        # simple friis equation in Pr = Pt + Gt + Gr + 20log10(free_space_path_loss)
        rssi = (
                self.TX_POWER     +
                self.ANTENNA_GAIN +  # tx
                self.ANTENNA_GAIN +  # rx
                (20 * math.log10(free_space_path_loss))
        )

        return rssi
    
    def _rssi_to_pdr(self, rssi):
        if rssi < min(self.RSSI_PDR_TABLE.keys()):
            pdr = 0.0
        elif rssi > max(self.RSSI_PDR_TABLE.keys()):
            pdr = 1.0
        else:
            floor_rssi = int(math.floor(rssi))
            pdr_low    = self.RSSI_PDR_TABLE[floor_rssi]
            if floor_rssi + 1 in self.RSSI_PDR_TABLE:
                pdr_high = self.RSSI_PDR_TABLE[floor_rssi + 1]
                pdr = (pdr_high - pdr_low) * (rssi - float(floor_rssi)) + pdr_low
            else:
                pdr = pdr_low

        assert pdr >= 0.0
        assert pdr <= 1.0

        return pdr
