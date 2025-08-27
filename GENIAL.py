# built-in
import logging
import random
import time
# third-party
import numpy as np
# local
import Defines as defines

def genial_genetic(gateway, wireless, candidate_parents,
                             old_parents, old_links, old_queues,
                             population_size=50, generations=50, mutation_prob=0.1,
                             max_children=3, max_hops=5):
    """
    Algorithm using a Genetic Algorithm to assign parents to robots under two-hop and latency constraints.
    Parameters:
    - gateway: the gateway node object
    - wireless: the wireless environment object (to get PDRs)
    - candidate_parents: dict mapping robot_id -> list of eligible parent robot objects
    - old_parents: dict mapping robot_id -> old parent_id
    - old_links: dict mapping robot_id -> number of links
    - old_queues: dict mapping robot_id -> current queue size
    - population_size: number of individuals in the GA population
    - generations: number of generations to run the GA
    - mutation_prob: probability of mutation per robot in an individual
    - max_children: maximum number of children a parent can have
    - max_hops: maximum allowed hops from robot to gateway
    Returns:
    - best_assignment: dict mapping robot_id -> selected parent robot object
    - best_score: fitness score of the best assignment
    - fitness_stats: dict with statistics about fitness evaluations
    """

    num_robots = gateway.num_robots

    # List of robot IDs needing a parent assignment
    robot_ids = list(candidate_parents.keys())
    # For each robot, list of eligible parent IDs
    parent_options = [candidate_parents[robot_id] for robot_id in robot_ids]

    # Stats
    fitness_stats = {
            'num_invalid_max_children': 0,
            'num_invalid_hops': 0,
            'num_invalid_cycles_disconnected': 0,
        }

    # Cache all PDRs
    pdr_cache = {}
    for rid in range(0, num_robots + 1):
        # all possible other robots + gateway (0)
        for pid in range(0, num_robots + 1):
            pair = (rid, pid)
            # Precompute PDRs for all needed pairs
            pdr_cache[pair] = wireless.get_pdr(pair[0], pair[1])

    # Helper: Generate a random individual (list of parents)
    def random_individual():
        return [random.choice(options) for options in parent_options]
        
    # Helper: fitness function, negative total latency, penalize constraint violations
    def fitness(individual):
        """
        Calculate fitness of an individual (robot-parent assignment).
        - Calculates expected throughput in slotframe.
        - Penalizes for parent overload (too many children).
        - Penalizes for frequent parent changes.
        - Calculates worst effective PDR in network.
        """

        # Use lists for speed
        new_links = [old_links.get(rid, 0) for rid in range(num_robots + 1)]
        children_count = [0] * (num_robots + 1)
        new_queues = [old_queues.get(rid, 0) for rid in range(num_robots + 1)]
        parent_map_subset = [parent.node_id for parent in individual]

        # Old and new PDRs as lists (0-index unused)
        old_pdrs = [pdr_cache[(rid, old_parents.get(rid, 0))] for rid in range(num_robots + 1)]
        new_pdrs = old_pdrs[:]

        # Build full parent map (index by node id) for this individual
        gateway_id = gateway.node_id
        full_parent_map = [gateway_id] * (num_robots + 1)
        for idx, rid in enumerate(robot_ids):
            full_parent_map[rid] = parent_map_subset[idx]
            children_count[full_parent_map[rid]] += 1

        # Enfonrce max children constraint
        if any(count > max_children for count in children_count):
            fitness_stats['num_invalid_max_children'] += 1
            return -1e6  # Very low fitness for invalid assignments

        # Early validity check: cycles or disconnected => instant very low fitness
        # Optional hop cap: capture from outer scope if present
        _max_hops = max_hops

        hop_by_robot = {}
        for rid in range(1, num_robots + 1):
            path, cycle, reached = _follow_to_gateway(full_parent_map, rid)
            hop_by_robot[rid] = len(path)  # At least 1 hop
            if cycle or not reached:
                fitness_stats['num_invalid_cycles_disconnected'] += 1
                return -1e6  # Very low fitness for invalid assignments
            if hop_by_robot[rid] > _max_hops:
                fitness_stats['num_invalid_hops'] += 1
                return -1e6
            
        # Compute throughput and unused links
        expected_throughput = 0.0
        unused_links_count = 0

        # Sort assigned robots by descending hop count (deepest first)
        ordered_robot_ids = sorted(range(1, num_robots + 1), key=lambda r: hop_by_robot[r], reverse=True)

        # For index lookup: map robot_id -> index in parent_map_subset
        rid_to_subset_idx = {rid: idx for idx, rid in enumerate(robot_ids)}

        # Process from deepest leaves upward
        for rid in ordered_robot_ids:
            if rid in rid_to_subset_idx:
                idx = rid_to_subset_idx[rid]
                pid = parent_map_subset[idx]
            else:
                # Node connected to gateway
                pid = gateway_id
            pdr = new_pdrs[rid]
            for _ in range(new_links[rid]):
                if new_queues[rid] > 0:
                    new_queues[rid] -= pdr
                    new_queues[pid] += pdr
                else:
                    unused_links_count += 1

        # Penalize queue overflows
        queue_penalty = 0.0
        for queue in new_queues:
            if queue > defines.MAX_QUEUE_LENGTH:
                logging.warning(f"Queue overflow detected: {queue} > {defines.MAX_QUEUE_LENGTH}")
                queue_penalty += (queue - defines.MAX_QUEUE_LENGTH)

        # End-to-end PDRs
        effective_pdrs = []
        for rid in robot_ids:
            path, _, _ = _follow_to_gateway(full_parent_map, rid, gateway_id=gateway_id)
            eff_pdr = _product_pdr_along_path(path, pdr_cache)
            effective_pdrs.append(eff_pdr)
        avg_pdr = sum(effective_pdrs) / len(effective_pdrs) if effective_pdrs else 0.0

        # Calculate fitness score
        fitness_score = (
            expected_throughput +
            avg_pdr * 100-
            unused_links_count -
            queue_penalty
        )

        return fitness_score
    
    # Initialize population with random feasible assignments
    population = [random_individual() for _ in range(population_size)]

    for gen in range(generations):
        # Evaluate fitness of all individuals in the population
        fitness_scores = [fitness(ind) for ind in population]
        # Selection: tournament (pick the better of two random individuals)
        selected = []
        for _ in range(population_size):
            i, j = random.sample(range(population_size), 2)
            selected.append(population[i] if fitness_scores[i] > fitness_scores[j] else population[j])
        # Crossover: for each pair, swap a random segment of parent assignments
        offspring = []
        for i in range(0, population_size, 2):
            parent1 = selected[i]
            parent2 = selected[i + 1] if i + 1 < population_size else selected[0]
            if len(robot_ids) > 1:
                cut = random.randint(1, len(robot_ids) - 1)
                child1 = parent1[:cut] + parent2[cut:]
                child2 = parent2[:cut] + parent1[cut:]
            else:
                child1, child2 = parent1, parent2  # No crossover needed for single robot
            offspring.extend([child1, child2])
        # Mutation: with some probability, randomly reassign a parent for each robot
        for child in offspring:
            for idx in range(len(child)):
                if random.random() < mutation_prob:
                    options = parent_options[idx]
                    child[idx] = random.choice(options)
        # Elitism: keep the best individuals for the next generation
        all_individuals = population + offspring
        all_scores = [fitness(ind) for ind in all_individuals]
        best_indices = np.argsort(all_scores)[-population_size:]
        population = [all_individuals[i] for i in best_indices]
    
    # After all generations, select the best assignment found
    best_individual = max(population, key=fitness)
    best_assignment = dict(zip(robot_ids, best_individual))
    best_score = fitness(best_individual)
    
    return best_assignment, best_score, fitness_stats

def genial(asn, robots, gateway, wireless, topology, experiment, population_size, num_generations):
    ti = time.time()

    old_parents = {robot.node_id: robot.parent_id for robot in robots}
    old_links = {robot.node_id: robot.num_links for robot in robots}
    old_queues = {robot.node_id: robot.get_queue_size() for robot in robots}
    old_children_count = {robot.node_id: robot.num_children for robot in robots}
    robot_map = {robot.node_id: robot for robot in robots}
    fitness_stats = None

    previous_assignments = {}
    for robot in robots:
        previous_parent = robot.parent_id
        if previous_parent == gateway.node_id:
            previous_assignments[robot.node_id] = gateway
        else:
            previous_assignments[robot.node_id] = robot_map[previous_parent]

    all_possible_assignments = {}
    best_score = None

    if topology != 'star':
        # reassess direct connectivity to gateway
        for robot in robots:
            pdr_to_gateway = wireless.get_pdr(robot.node_id, gateway.node_id)
            if pdr_to_gateway > defines.PDR_THRESHOLD:
                # if PDR to gateway is above threshold, set gateway as parent
                robot.parent_id = gateway.node_id
                robot.num_hops = 1  # Directly connected to gateway
            else:
                # it needs to find a new parent
                robot.parent_id = None  # reset parent
        
        # parent reassessment
        for robot in robots:
            if robot.parent_id == None:
                # if not connected to gateway, gather parent candidates
                parent_candidates = []
                other_robots = []
                for other_robot in robots:
                    if other_robot.node_id != robot.node_id:
                        pdr = wireless.get_pdr(robot.node_id, other_robot.node_id)
                        other_robots.append(other_robot)
                        if pdr > defines.PDR_THRESHOLD:
                            parent_candidates.append(other_robot)
                
                if not parent_candidates:
                    # Add all, let GENIAL decide
                    parent_candidates = other_robots
                
                all_possible_assignments[robot.node_id] = parent_candidates

        assignment_needed = any(len(candidates) > 0 for candidates in all_possible_assignments.values())

        best_assignment = previous_assignments # fallback to previous assignments if no valid assignment found

        if assignment_needed:
            # Use genetic algorithm to find the best parent assignment
            best_assignment, best_score, fitness_stats = genial_genetic(
                gateway, wireless, all_possible_assignments, old_parents, old_links, old_queues, 
                population_size, num_generations
            )
        
        # Reset children count
        for robot in robots:
            robot.children = []
            robot.num_children = 0

        # Apply the best assignment to robots
        for robot in robots:
            if robot.node_id in best_assignment:
                robot.parent_id = best_assignment[robot.node_id].node_id
                # increase children count for the new parent
                parent = best_assignment[robot.node_id]
                if parent.node_id != gateway.node_id:
                    parent.num_children += 1
                    parent.children.append(robot)
            else:
                robot.parent_id = gateway.node_id  # fallback to gateway if no assignment found

        for robot in robots:
            old_parent = old_parents[robot.node_id]
            new_parent = robot.parent_id
            if new_parent != old_parent:
                # Replace link with old parent with new parent
                result, slot, channel = gateway.replace_link(robot, old_parent, new_parent)
                if not result:
                    # fallback to old parent
                    robot.parent_id = old_parent
                    gateway.schedule[slot, channel] = gateway.pair_to_index(robot.node_id, old_parent)
                    robot.num_links += 1

    robot_actions = {}

    # Decide to add, hold or remove links
    for robot in robots:
        queue = robot.get_queue_size()
        parent = next((node for node in robots if node.node_id == robot.parent_id), gateway)
        children = robot.children
        pdr = wireless.get_pdr(robot.node_id, parent.node_id)
        num_links = robot.num_links
        parent_queue = parent.get_queue_size() if parent.node_id != gateway.node_id else None
        num_children = robot.num_children
        assert num_children == len(children), f"Robot {robot.node_id} has {num_children} children but found {len(children)} in the list."
        expected_queue = queue + sum([child.num_links + 1 for child in children])  # Expected queue size considering children, + 1 in case these robots decide to add one link

        if expected_queue > num_links and  num_links < (defines.MAX_LINKS_PER_ROBOT / parent.num_children if parent.num_children > 0 else defines.MAX_LINKS_PER_ROBOT):
            # If expected queue is higher than the number of provisioned links and robot has less than max links, add a link
            action = "add"
            logging.debug(f"Robot {robot.node_id} adding link to Parent {parent.node_id}. Queue: {queue}, Expected: {expected_queue}, Links: {num_links}")
        elif num_links > expected_queue or (parent_queue is not None and parent_queue > defines.PARENT_QUEUE_LIMIT):
            # If there are more links than needed for the expected queue or if parent queue is high, remove a link
            if num_links > 1:
                action = "remove"
                logging.debug(f"Robot {robot.node_id} removing link to Parent {parent.node_id}. Queue: {queue}, Expected: {expected_queue}, Links: {num_links}")
            else:
                action = "hold" # Always keep at least one link
        else:
            # If queue is moderate and parent queue is acceptable, hold the link
            action = "hold"

        robot_actions[robot.node_id] = action

        # Apply the actions to the gateway's schedule
        value = gateway.apply_action(robot, parent, action)
        if not value:
            if not experiment:
                logging.warning(f"Failed to apply action {action} for Robot {robot.node_id} with Parent {parent.node_id}.")

    # Log the scheduler state
    log_scheduler_state(
        asn=asn,
        robots=robots,
        wireless=wireless,
        old_parents=old_parents,
        candidate_parents=all_possible_assignments,
        actions=robot_actions,
        fitness_score=best_score,
    )

    tf = time.time()
    execution_time = tf - ti
    logging.info(f"GENIAL execution time: {execution_time:.2f} seconds.")

    return fitness_stats, execution_time

def log_scheduler_state(asn, robots, wireless,  old_parents, candidate_parents, actions, fitness_score=None):
    logging.info(f"ASN: {asn}")
    if fitness_score is not None:
            logging.info(f"Fitness Score: {fitness_score}")
    for robot in robots:
        old_parent = old_parents.get(robot.node_id, 'N/A')
        new_parent = robot.parent_id
        pdr_with_new_parent = wireless.get_pdr(robot.node_id, new_parent)
        queue_size = robot.get_queue_size()
        num_links = robot.num_links
        num_children = robot.num_children
        candidates = candidate_parents.get(robot.node_id, [])
        candidate_ids = [p.node_id if hasattr(p, 'node_id') else p for p in candidates]
        action = actions.get(robot.node_id, 'N/A')
        logging.info(
            f"Robot {robot.node_id}: Queue={queue_size}, Old Parent={old_parent}, New Parent={new_parent}, "
            f"Num Links={num_links}, Num Children={num_children}, Candidates={candidate_ids}, Action={action}"
        )
        logging.info(f"  PDR with New Parent: {pdr_with_new_parent:.2f}")
        logging.info(f"  PDR with Gateway: {wireless.get_pdr(robot.node_id, 0):.2f}")

def _follow_to_gateway(parent_map, start, gateway_id=0, max_steps=10000):
    """
    Follow parents from start to gateway_id using parent_map (indexable by node id).
    Returns (path_nodes_inclusive, cycle_detected, reached_gateway).
    """
    seen = set()
    path = [start]
    cur = start
    steps = 0
    while cur != gateway_id and steps < max_steps:
        if cur in seen:
            return path, True, False
        seen.add(cur)
        parent = parent_map[cur]
        if parent is None or parent < 0 or parent >= len(parent_map):
            return path, False, False
        path.append(parent)
        cur = parent
        steps += 1
    return path, False, (cur == gateway_id)

def _product_pdr_along_path(path, pdr_cache):
    """
    Compute product of PDRs along consecutive edges in path.
    """
    if len(path) < 2:
        return 0.0
    prod = 1.0
    for i in range(len(path) - 1):
        u, v = path[i], path[i + 1]
        prod *= pdr_cache.get((u, v), 0.0)
        if prod <= 0.0:
            return 0.0
    return prod
