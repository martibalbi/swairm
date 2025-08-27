# built-in
import random
import logging
import argparse
import cProfile
import pstats
from datetime import datetime
import os
# third-party
import matplotlib.pyplot as plt
import numpy as np
# local
import Defines as defines
from Robot import Robot
from Gateway import Gateway
from Wireless import Wireless
from GENIAL import genial
from OST import initialize_ost_star, visualize_ost_schedule, visualize_resource_tree, ost_scheduler

# Set up logging
log_dir = "logs"
os.makedirs(log_dir, exist_ok=True)

log_filename = f"{log_dir}/scheduler_{datetime.now().strftime('%Y%m%d_%H%M%S')}.log"
logging.basicConfig(
    filename=log_filename,
    filemode='w',
    level=logging.DEBUG,
    format='%(asctime)s - %(levelname)s - %(message)s'
)
# Suppress all matplotlib logs below WARNING
logging.getLogger('matplotlib').setLevel(logging.WARNING)
logging.getLogger('PIL').setLevel(logging.WARNING)

def run_simulation(topology='mesh', scheduler='genial', num_robots=defines.NUM_ROBOTS, mobility=False, experiment=False, 
                   field_length=100, field_width=50, population_size=50, num_generations=50, randomize=False, random_seed=42,
                   slotframe_length=defines.SLOTFRAME_LENGTH):
    # Set random seed for reproducibility
    if not randomize:
        random.seed(random_seed)
        np.random.seed(random_seed)

    # initialize robots at random positions
    robots = []
    for i in range(num_robots):
        x = random.uniform(0, field_length)
        y = random.uniform(0, field_width)
        robots.append(Robot(node_id=i+1, x=x, y=y))

    # initialize gateway at top middle of the field
    gateway = Gateway(node_id=0, x=field_length/2, y=field_width+2,  
                      slotframe_length=slotframe_length, num_channels=defines.NUM_CHANNELS,
                      robots=robots)

    # Put them together
    nodes = [gateway] + robots

    # initialize wireless medium
    wireless = Wireless(nodes=nodes, scheduler=scheduler)

    node_lookup = {n.node_id: n for n in robots + [gateway]}

    # Indicate elements to robots and gateway
    for node in nodes:
        node.indicate_elements(wireless, node_lookup)

    # initialize connectivity
    wireless.initialize_connectivity()

    # initialize minimal schedule (1 link per robot to gateway)
    if scheduler == 'genial':
        gateway.init_minimal_schedule()
        if not experiment:
            gateway.print_schedule()
            print("Schedule initialized:")
    elif scheduler == 'ost':
        initialize_ost_star(robots, gateway)

    if not experiment:
        print("Simulation initialized with:")
        print(f"{num_robots} robots and {defines.NUM_GATEWAYS} gateway(s).")
    logging.info(f"Simulation initialized with {num_robots} robots and {defines.NUM_GATEWAYS} gateway(s).")
    logging.info(f"Scheduler: {scheduler}, Mobility: {mobility}, Topology: {topology}")

    if experiment:
        plt.ioff()  # Turn off interactive mode
        # Store results to return
        packets_received = {robot.node_id: 0 for robot in robots}
        latencies_exp = {robot.node_id: [] for robot in robots}
        queue_sizes_history = {robot.node_id: [] for robot in robots}
        num_children_history = {robot.node_id: [] for robot in robots}
        num_links_history = {robot.node_id: [] for robot in robots}
        pdr_history = {robot.node_id: [] for robot in robots}
        packets_lost_wireless = {robot.node_id: 0 for robot in robots}
        packets_lost_latency = {robot.node_id: 0 for robot in robots}
        packets_lost_queue = {robot.node_id: 0 for robot in robots}
        fitness_stats_history = []
        execution_times_history = []
    else:
        plt.ion()
        fig, ax = plt.subplots(figsize=(10, 6))
    
    # Main simulation loop
    epoch = 0
    for asn in range(defines.NUM_ASNS):
        # 1. Packet generation
        if asn % slotframe_length == 0:
            for robot in robots:
                # Simulate packet generation
                robot.generate_packet(asn)
                logging.debug(f"ASN {asn}: Robot {robot.node_id} generated a packet. Queue size: {robot.get_queue_size()}")
                logging.debug(f"ASN {asn}: Robot {robot.node_id} current parent: {robot.parent_id}, num children: {robot.num_children}")

        # 2. Robot movement (every MOVING_INTERVAL)
        if asn % defines.MOVING_INTERVAL == 0 and mobility:
            for robot in robots:
                robot.move_straight_with_random_turn(field_length, field_width, robots, speed=1)
            # 3. Wireless connectivity update (after movement)
            wireless.update_connectivity()
        if asn % defines.MOVING_INTERVAL == 0:
            # Plot the network
            if not experiment:
                gateway.plot_network(field_length, field_width, scheduler, ax=ax, asn=asn)
                plt.pause(0.1)

        # 4. RPL DIO/DAO simulation
        # Update DIO timers for all robots and gateway
        if scheduler == 'ost':
            for node in robots + [gateway]:
                node.trickle_increment(asn)
                # update ranks
                if node in robots:
                    parent = node_lookup.get(node.parent_id)
                    if scheduler == 'ost':
                        node.update_rank(parent)
        
            # DIO (Routing Updates)
            skip_comms = False
            if asn % defines.RPL_SCHEDULE_LENGTH == 0:
                wireless.send_rpl_dio(asn % slotframe_length, defines.AUS_CHANNEL, asn)
                skip_comms = True

            # DAO (Parent-Child Updates)
            # Clear children
            for n in robots + [gateway]:
                n.children = []
                n.num_children = 0

            for r in robots:
                if r.parent_id is not None:
                    parent = node_lookup[r.parent_id]
                    parent.children.append(r)
                    parent.num_children += 1
        
        # 5. Scheduling
        # Call the GENIAL
        if asn % defines.SCHEDULER_INTERVAL == 0 and asn > 0:
            epoch += 1
            logging.info(f"ASN {asn}: Running scheduler at epoch {epoch}.")
            if scheduler == 'genial':
                fitness_stats, execution_times = genial(asn, robots, gateway, wireless, topology, experiment,
                                                 population_size, num_generations)
            elif scheduler == 'ost':
                ost_scheduler(robots, gateway, asn)
            for robot in robots:
                if experiment:
                    if scheduler == 'genial':
                        fitness_stats_history.append(fitness_stats)
                        execution_times_history.append(execution_times)
                    queue_sizes_history[robot.node_id].append(robot.get_queue_size())
                    num_children_history[robot.node_id].append(robot.num_children)
                    num_links_history[robot.node_id].append(robot.num_links if scheduler == 'genial' else robot.pts_params['N'])
                    pdr_history[robot.node_id].append(wireless.get_pdr(robot.node_id, robot.parent_id)*100)
        
        # 6. Communication simulation (send/receive on scheduled links)
        # Get current slot
        genial_slot = asn % slotframe_length

        for channel in range(defines.NUM_CHANNELS):
            if scheduler == 'genial':
                # Check if the current slot/channel pair is assigned to any link
                if gateway.schedule[genial_slot, channel] != 0:
                    # Get the pair index from the schedule
                    pair_index = gateway.schedule[genial_slot, channel]
                    # Get node IDs from the pair index
                    sender_id, receiver_id = gateway.index_to_pair(pair_index)
                    # Find the sender and receiver robots
                    sender = node_lookup.get(sender_id)
                    receiver = node_lookup.get(receiver_id)
                    if sender and receiver:
                        # simulate communication
                        wireless.simulate_communication(sender, receiver, genial_slot, channel, asn)
            elif scheduler == 'ost':
                # Go through robots and check PTS parameters
                busy_robots = []
                for robot in robots:
                    pts_N = robot.pts_params.get('N')
                    pts_offset = robot.pts_params.get('offset')
                    pts_channel = robot.pts_params.get('channel')
                    slotframe_length_pts = 2 ** pts_N
                    pts_slot = asn % slotframe_length_pts
                    if pts_offset == pts_slot and pts_channel == channel:
                        receiver = node_lookup.get(robot.parent_id)
                        if (robot not in busy_robots) and (receiver not in busy_robots):
                            if not skip_comms:
                                wireless.simulate_communication(robot, receiver, pts_slot, pts_channel, asn)
                                logging.debug(f"ASN {asn}: Robot {robot.node_id} sent packet to Node {receiver.node_id} in Slot {pts_slot}, Channel {pts_channel}.")
                                busy_robots.append(receiver)
                                busy_robots.append(robot)
                        else:
                            logging.warning(f"Robot {robot.node_id} or Node {receiver.node_id} is already busy in slot {pts_slot}, channel {pts_channel} at ASN {asn}.")
                            logging.debug(f"Robot {receiver.node_id} resource tree: {receiver.resource_tree}")
                            
    # After the loop ends, close the plot and print a message
    if not experiment:
        plt.close(fig)

    # 7. Visualization, stats, logging, etc.
    if not experiment:
        print("Simulation completed after {} ASNs.".format(defines.NUM_ASNS))
        print("Packets received at gateway:")
    for robot in robots:
        if not experiment:
            print(f"Robot {robot.node_id}: {gateway.packets_received[robot.node_id]} packets received.")
        logging.debug(f"Robot {robot.node_id}: {gateway.packets_received[robot.node_id]} packets received.")
        latencies = gateway.latencies[robot.node_id]
        if latencies:
            avg_latency = sum(latencies) / len(latencies)
            if not experiment:
                print(f"Robot {robot.node_id}: Average latency = {avg_latency:.2f} ASNs, Max latency = {max(latencies)} ASNs, Min latency = {min(latencies)} ASNs")
            logging.debug(f"Robot {robot.node_id}: Average latency = {avg_latency:.2f} ASNs, Max latency = {max(latencies)} ASNs, Min latency = {min(latencies)} ASNs")
        else:
            if not experiment:
                print(f"Robot {robot.node_id}: No packets received, no latency data.")
    if not experiment:
        print(f"Robot queue sizes:")
    for robot in robots:
        if not experiment:
            print(f"Robot {robot.node_id}: {robot.get_queue_size()} packets in queue.")
            print(f"Number of children: {robot.num_children}")
            print(f"Packets lost due to: wireless: {robot.num_packets_lost_wireless}, latency: {robot.num_packets_lost_latency}, queue overflow: {robot.num_packets_lost_queue}")
        logging.debug(f"Robot {robot.node_id}: {robot.get_queue_size()} packets in queue.")
        logging.debug(f"Robot {robot.node_id}: Number of children: {robot.num_children}")
    if scheduler == 'genial' and not experiment:
        print("Final schedule:")
        gateway.print_schedule()
    elif scheduler == 'ost':
        if not experiment:
            visualize_ost_schedule(robots, gateway, num_robots)
            plt.pause(50)

    # Collect results after simulation
    if experiment:
        for robot in robots:
            packets_received[robot.node_id] = gateway.packets_received.get(robot.node_id, 0)
            latencies_exp[robot.node_id] = gateway.latencies.get(robot.node_id, [])
            packets_lost_wireless[robot.node_id] = robot.num_packets_lost_wireless
            packets_lost_latency[robot.node_id] = robot.num_packets_lost_latency
            packets_lost_queue[robot.node_id] = robot.num_packets_lost_queue

        return {
            'packets_received': packets_received,
            'latencies': latencies_exp,
            'packets_lost_wireless': packets_lost_wireless,
            'packets_lost_latency': packets_lost_latency,
            'packets_lost_queue': packets_lost_queue,
            'queue_sizes_history': queue_sizes_history,
            'num_children_history': num_children_history,
            'num_links_history': num_links_history,
            'pdr_history': pdr_history,
            'robots': robots,
            'gateway': gateway,
            'fitness_stats': fitness_stats_history if scheduler == 'genial' else None,
            'execution_times': execution_times_history if scheduler == 'genial' else None
        }

if __name__ == "__main__":
    # Parse command line arguments
    parser = argparse.ArgumentParser(description="Simulate wireless network (star or mesh).")
    parser.add_argument('--star', action='store_true', help="Use star topology (default is mesh)")
    parser.add_argument('--scheduler', default='genial', choices=['genial', 'ost'], help="Choose the scheduler to use (default is GENIAL)")
    parser.add_argument('--mobility', action='store_true', help="Enable robot mobility")
    parser.add_argument('--experiment', action='store_true', help="Run in experiment mode to collect results")
    parser.add_argument('--field_length', type=float, default=100, help='Length of the robot field')
    parser.add_argument('--field_width', type=float, default=50, help='Width of the robot field')
    parser.add_argument('--population_size', type=int, default=50, help='Population size for the genetic algorithm')
    parser.add_argument('--num_generations', type=int, default=50, help='Number of generations for the genetic algorithm')
    parser.add_argument('--profile_run', action='store_true', help="Enable profiling of the simulation run")
    parser.add_argument('--randomize', action='store_true', help="Randomize the seed for each run (default is fixed seed for reproducibility)")
    parser.add_argument('--num_robots', type=int, default=defines.NUM_ROBOTS, help='Number of robots in the simulation (default is defined in Defines.py)')
    parser.add_argument('--random_seed', type=int, default=42, help='Random seed for reproducibility (default is 42)')
    parser.add_argument('--slotframe_length', type=int, default=defines.SLOTFRAME_LENGTH, help='Length of the slotframe (default is defined in Defines.py)')
    args = parser.parse_args()
    topology = 'star' if args.star else 'mesh'
    mobility = args.mobility
    experiment = args.experiment
    field_length = args.field_length
    field_width = args.field_width
    scheduler = args.scheduler
    population_size = args.population_size
    num_generations = args.num_generations
    profile_run = args.profile_run
    randomize = args.randomize
    num_robots = args.num_robots
    random_seed = args.random_seed
    slotframe_length = args.slotframe_length

    # Disable logging if experiment mode is enabled
    if experiment:
        logging.disable(logging.CRITICAL)
    
    if profile_run:
        # Set up the profiler
        profiler = cProfile.Profile()
        profiler.enable()

    # Run the simulation
    run_simulation(topology, scheduler, num_robots, mobility, experiment, field_length, field_width, 
                   population_size, num_generations, randomize, random_seed, slotframe_length)

    if profile_run:
        # End the profiler and print stats
        profiler.disable()
        stats = pstats.Stats(profiler).strip_dirs().sort_stats('cumulative')
        stats.print_stats(40) # Print top 40 lines