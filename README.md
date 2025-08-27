# SWAIRM

<img src="media/swairm_sim_gif.gif" alt="Demo" width="640">

## Overview
This project simulates a multi-robot wireless network with two schedulers: GENIAL Orchestrator based on a genetic algorithm for dynamic parent assignment and link provisioning, and OST that implements autonomous slot selection with periodic and on-demand provisioning under a TSCH-like slotted model. It includes mobility, wireless PDR modeling, RPL-like rank updates, and visualization tools.

## Features
- GENIAL Orchestrator with GA: optimizes parent assignments under constraints (max children, hop limits, cycles), and provisions add/hold/remove link actions per robot based on queue and parent load.
- OST scheduler: AUS for control, PTS/PRS for periodic provisioning, and ODP for on-demand retries; channel offset selection per OST design; resource-tree conflict checks across ancestor/descendant allocations.
- TSCH-like time simulation: slotframes, multiple channels, scheduled link transmissions, queueing, latency collection, and packet-loss accounting (wireless, latency, queue).
- Mobility: simple movement models with wall bounce and collision avoidance.
- Wireless model: distance-based Friis RSSI with a randomized “Pister-hack” shift; RSSI-to-PDR mapping from Berkeley dataset interpolation.
- Visualizations: network topology, OST schedule (TX/RX with channel colors), and resource-tree occupancy.
- Experiment mode: collects time-series and aggregate metrics for analysis.

## Project Structure
- `Defines.py` — Global constants for slotframe, channels, thresholds, OST/RPL parameters, and simulation sizes.
- `Gateway.py` — Central scheduler and schedule matrix, round-robin minimal schedule, link replacement, conflict-free add/remove, and schedule rendering helpers.
- `GENIAL.py` — GENIAL orchestrator: candidate parent discovery, fitness (throughput, effective PDR, penalties), parent changes and link actions, and state logging.
- `Node.py` — Base node with queues, RPL Trickle timers, rank updates, parent update handling, OST resource allocation helpers, and ODP search.
- `OST.py` — OST scheduler: AUS/PTS/PRS initialization, channel offset function, resource-tree conflict detector, visualization utilities, and periodic provisioning loop.
- `Robot.py` — Robot subclass with movement models and packet generation with queue management and stats.
- `Wireless.py` — Connectivity matrix, RSSI/PDR conversion, simulated communications, and RPL DIO broadcast step.
- `Simulate.py` — Entrypoint/runner with CLI, orchestration loop, visualization hooks, stats collection, and optional profiling.
- `Utils.py` — Distance helper and pastel palette.

## Quick Start
1. Requirements
    - Python 3.9+ recommended.

2. Install
    - Create a virtual environment and install dependencies in `requirements.txt`.

3. Run a simulation
    - GENIAL orchestrator, mesh topology, default params:
    ```
    python Simulate.py
    ```
    - OST scheduler, star topology:
    ```
    python Simulate.py --star --scheduler ost
    ```
    - Enable mobility:
    ```
    python Simulate.py --mobility
    ```
    - Collect data without GUI/log spam:
    ```
    python Simulate.py --experiment
    ```
    - Change scale or frame:
    ```
    python Simulate.py --num_robots 30 --slotframe_length 101
    ```
All CLI flags are documented in Simulate.py, including population size and generations for GA, profiling, random seed, and field size.

## Key Concepts
- Time model: The system advances in ASNs with a slotframe of length SLOTFRAME_LENGTH and NUM_CHANNELS channels. genial uses a schedule matrix; OST uses per-link periodic offsets in power-of-two slotframes augmented by on-demand gaps.
- Wireless/PDR: Connectivity is recomputed with node movement using a Friis-based path loss and random shift; PDR is interpolated from an RSSI table. Transmissions succeed Bernoulli with PDR; failed packets may be retained or dropped depending on an “ack” coin toss and policy, with counters tracking losses.
- RPL-like ranks: Nodes update rank from parent based on ETX 1/pdr. Trickle timers control DIO emission; the Wireless layer broadcasts DIOs periodically over an OST control cadence in the main loop.
- OST resource tree: Allocation ensures no conflicts across ancestors/descendants in the binary resource tree for slotframes 2^N. Parents maintain PRS parameters per child; children track PTS; on parent changes, resources are reallocated and trees updated atomically when successful.
- GA fitness (GENIAL): Penalizes invalids (cycles, hop cap, parent over-saturation), queue overflow, and unused links, and rewards higher average end-to-end PDR product across paths and expected throughput; maintains constraints like max children and hop limits.

## Usage Patterns
- Baseline schedule (GENIAL): Gateway.init_minimal_schedule() provisions 1 cell per robot to the gateway in a skewed round-robin without slot conflicts for single-hop baselines.
- Parent reassessment (GENIAL): For non-star topology, robots with good PDR to the gateway pick the gateway; others collect candidate parent lists by PDR threshold, then the GA runs to assign parents under constraints and quality objectives.
- Link scaling (GENIAL): Per robot, add/hold/remove link decisions reflect current and expected queues, parent pressure, and limits on per-parent link budget.
- OST provisioning: initialize_ost_star assigns AUS and initial PTS/PRS with N≈ceil(log2(num_robots)), then periodic_provisioning adapts N. On failed transmissions, ODP searches for the earliest m in the next few slots where both endpoints are idle.

## CLI Reference
- `--star`: Use star topology; default is mesh.
- `--scheduler` {genial,ost}: Choose scheduler.
- `--mobility`: Enable robot movement each MOVING_INTERVAL.
- `--experiment`: Headless metrics mode, returns dictionaries for analysis.
- `--field_length`, `--field_width`: Scene dimensions.
- `--population_size`, `--num_generations`: GA parameters for GENIAL.
- `--profile_run`: Enable cProfile.
- `--randomize`, `--random_seed`: Seed control for reproducibility.
- `--num_robots`: Number of robots to instantiate.
- `--slotframe_length`: Override default slotframe length.

## Outputs and Metrics
- Packets received at gateway per robot and latency distributions per robot.
- Loss counters: wireless, queue overflow, and max-latency drops.
- Time series: queue size, number of children, links (GENIAL) or N (OST), and observed PDR to parent.
- Fitness stats and execution times per scheduling epoch when enabled.

## Visualization
- Topology and parent arrows: Gateway.plot_network() with live updates each MOVING_INTERVAL.
- OST schedule heatmap: visualize_ost_schedule() shows TX/RX events and channel offsets across ASNs.
- Resource tree: visualize_resource_tree() paints free vs taken slots for a node’s allocation tree.
